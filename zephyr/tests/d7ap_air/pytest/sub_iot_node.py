# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

"""Helpers running Sub-IoT native_sim nodes and talking to their serial modem interface.

Also provides the pytest fixtures and hook of the Sub-IoT tests, to import in a conftest.py.
"""

from __future__ import annotations

import logging
import os
import random
import re
import select
import socket
import subprocess
import termios
import threading
import time
import tty
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from pathlib import Path

import pytest

logger = logging.getLogger(__name__)

# Modem interface frame: sync, version, counter, type, length, CRC16 (big endian), payload
FRAME_SYNC = 0xC0
FRAME_VERSION = 0x00
FRAME_HEADER_SIZE = 7

FRAME_TYPE_ALP_DATA = 0x01
FRAME_TYPE_PING_REQUEST = 0x02
FRAME_TYPE_PING_RESPONSE = 0x03
FRAME_TYPE_LOGGING = 0x04
FRAME_TYPE_REBOOTED = 0x05

# ALP operation codes
ALP_OP_READ_FILE_DATA = 1
ALP_OP_RETURN_FILE_DATA = 32
ALP_OP_STATUS = 34
ALP_OP_RESPONSE_TAG = 35
ALP_OP_FORWARD = 50
ALP_OP_REQUEST_TAG = 52

ALP_ITF_ID_D7ASP = 0xD7

# The UART of the modem interface, see the native_sim overlays of the samples
MODEM_UART = 'uart_1'

# UDP ports of the air medium: below the Linux ephemeral port range
UDP_PORT_MIN = 10000
UDP_PORT_MAX = 32000

# Console lines of each node shown when a test fails
CONSOLE_TAIL_LINES = 30

ANSI_ESCAPE = re.compile(r'\x1b\[[0-9;]*m')
PTY_LINE = re.compile(r'^(\S+) connected to pseudotty: (\S+)')


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE, as computed by the Sub-IoT crc component."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def encode_frame(counter: int, frame_type: int, payload: bytes) -> bytes:
    crc = crc16(payload)
    header = bytes(
        [FRAME_SYNC, FRAME_VERSION, counter & 0xFF, frame_type, len(payload), crc >> 8, crc & 0xFF]
    )
    return header + payload


@dataclass
class Frame:
    counter: int
    type: int
    payload: bytes


class FrameDecoder:
    """Splits a modem interface byte stream into frames, checking their CRC."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> list[Frame]:
        self.buffer += data
        frames = []

        while True:
            start = self._find_sync()
            del self.buffer[:start]
            if len(self.buffer) < FRAME_HEADER_SIZE:
                break

            length = self.buffer[4]
            if len(self.buffer) < FRAME_HEADER_SIZE + length:
                break

            header = self.buffer[:FRAME_HEADER_SIZE]
            payload = bytes(self.buffer[FRAME_HEADER_SIZE : FRAME_HEADER_SIZE + length])
            if crc16(payload) != ((header[5] << 8) | header[6]):
                # Not a frame: resynchronize on the next sync byte
                self.crc_errors += 1
                del self.buffer[:1]
                continue

            frames.append(Frame(counter=header[2], type=header[3], payload=payload))
            del self.buffer[: FRAME_HEADER_SIZE + length]

        return frames

    def _find_sync(self) -> int:
        for i, byte in enumerate(self.buffer):
            if byte != FRAME_SYNC:
                continue
            if (i + 1) < len(self.buffer) and self.buffer[i + 1] != FRAME_VERSION:
                continue
            return i
        return len(self.buffer)


def _parse_length(data: bytes, pos: int) -> tuple[int, int]:
    """Decode an ALP length operand, return the value and the position after it."""
    if pos >= len(data):
        raise ValueError('Missing length operand')
    size = data[pos] >> 6
    if pos + 1 + size > len(data):
        raise ValueError('Truncated length operand')
    value = data[pos] & 0x3F
    for byte in data[pos + 1 : pos + 1 + size]:
        value = (value << 8) | byte
    return value, pos + 1 + size


@dataclass
class AlpAction:
    ctrl: int
    op: int
    file_id: int | None = None
    offset: int | None = None
    data: bytes = b''
    itf_id: int | None = None
    tag_id: int | None = None


def parse_alp(payload: bytes) -> list[AlpAction]:
    """Parse the ALP actions a modem sends to its host."""
    actions = []
    pos = 0

    while pos < len(payload):
        ctrl = payload[pos]
        op = ctrl & 0x3F
        pos += 1

        if op == ALP_OP_RETURN_FILE_DATA:
            file_id = payload[pos]
            offset, pos = _parse_length(payload, pos + 1)
            length, pos = _parse_length(payload, pos)
            data = payload[pos : pos + length]
            if len(data) != length:
                raise ValueError('Truncated file data')
            pos += length
            actions.append(AlpAction(ctrl=ctrl, op=op, file_id=file_id, offset=offset, data=data))
        elif op == ALP_OP_STATUS and (ctrl >> 6) == 1:
            itf_id = payload[pos]
            length, pos = _parse_length(payload, pos + 1)
            data = payload[pos : pos + length]
            pos += length
            actions.append(AlpAction(ctrl=ctrl, op=op, itf_id=itf_id, data=data))
        elif op == ALP_OP_STATUS and (ctrl >> 6) == 0:
            actions.append(AlpAction(ctrl=ctrl, op=op, data=payload[pos : pos + 1]))
            pos += 1
        elif op == ALP_OP_RESPONSE_TAG:
            actions.append(AlpAction(ctrl=ctrl, op=op, tag_id=payload[pos]))
            pos += 1
        else:
            raise ValueError(f'Unexpected ALP operation 0x{ctrl:02x} at {pos - 1}')

    return actions


def find_free_udp_ports(count: int) -> int:
    """Return the first of count consecutive free UDP ports on the loopback interface."""
    for _ in range(100):
        base = random.randrange(UDP_PORT_MIN, UDP_PORT_MAX - count + 1)
        sockets = []
        try:
            for i in range(count):
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sockets.append(sock)
                sock.bind(('127.0.0.1', base + i))
        except OSError:
            continue
        finally:
            for sock in sockets:
                sock.close()
        return base
    raise RuntimeError('No free UDP ports')


class Node:
    """A native_sim executable running in real time, with its console and modem UART."""

    def __init__(self, name: str, build_dir: Path, args: list[str]) -> None:
        self.name = name
        self.exe = Path(build_dir) / 'zephyr' / 'zephyr.exe'
        self.args = args
        self.proc: subprocess.Popen | None = None
        self.lines: list[str] = []
        self.ptys: dict[str, str] = {}
        self.frames: list[Frame] = []
        self.decoder = FrameDecoder()
        self.uart_fd: int | None = None
        self._cond = threading.Condition()
        self._threads: list[threading.Thread] = []
        self._stop = threading.Event()

    def start(self, open_uart: bool = False) -> None:
        cmd = [str(self.exe), '--rt', *self.args]
        if open_uart:
            # Hold the modem interface output until the test is connected
            cmd.append(f'--{MODEM_UART}_wait_uart')
        logger.info('%s: %s', self.name, ' '.join(cmd))
        self.proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            text=True,
            errors='replace',
        )
        self._start_thread(self._read_console)

        if open_uart:
            pty = self.wait_for_pty(MODEM_UART, timeout=10)
            self.uart_fd = os.open(pty, os.O_RDWR | os.O_NOCTTY)
            # Keep what the node has sent since: setraw() discards it by default
            tty.setraw(self.uart_fd, termios.TCSANOW)
            self._start_thread(self._read_uart)

    def stop(self) -> None:
        self._stop.set()
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        for thread in self._threads:
            thread.join(timeout=5)
        if self.uart_fd is not None:
            os.close(self.uart_fd)
            self.uart_fd = None

    def _start_thread(self, target) -> None:
        thread = threading.Thread(target=target, daemon=True)
        thread.start()
        self._threads.append(thread)

    def _read_console(self) -> None:
        assert self.proc is not None and self.proc.stdout is not None
        for raw in self.proc.stdout:
            line = ANSI_ESCAPE.sub('', raw).rstrip()
            logger.debug('%s: %s', self.name, line)
            with self._cond:
                if match := PTY_LINE.match(line):
                    self.ptys[match.group(1)] = match.group(2)
                self.lines.append(line)
                self._cond.notify_all()

    def _read_uart(self) -> None:
        assert self.uart_fd is not None
        while not self._stop.is_set():
            ready, _, _ = select.select([self.uart_fd], [], [], 0.1)
            if not ready:
                continue
            try:
                data = os.read(self.uart_fd, 256)
            except OSError:
                break
            if not data:
                break
            logger.debug('%s: UART RX %s', self.name, data.hex())
            frames = self.decoder.feed(data)
            with self._cond:
                self.frames.extend(frames)
                self._cond.notify_all()

    def _wait(self, predicate, timeout: float):
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                result = predicate()
                if result:
                    return result
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                if self.proc is not None and self.proc.poll() is not None:
                    # Process exited: no more output will arrive
                    self._cond.wait(timeout=min(remaining, 0.2))
                    return predicate()
                self._cond.wait(timeout=remaining)

    def console_tail(self, count: int = CONSOLE_TAIL_LINES) -> str:
        """Return the last console lines."""
        with self._cond:
            return '\n'.join(self.lines[-count:])

    def wait_for_line(self, pattern: str, timeout: float) -> re.Match | None:
        regex = re.compile(pattern)

        def search():
            for line in self.lines:
                if match := regex.search(line):
                    return match
            return None

        return self._wait(search, timeout)

    def wait_for_pty(self, uart: str, timeout: float) -> str:
        pty = self._wait(lambda: self.ptys.get(uart), timeout)
        if pty is None:
            raise TimeoutError(f'{self.name}: no pseudo terminal for {uart}')
        return pty

    def wait_for_frame(self, predicate, timeout: float) -> Frame | None:
        def search():
            for frame in self.frames:
                if predicate(frame):
                    return frame
            return None

        return self._wait(search, timeout)

    def send(self, data: bytes) -> None:
        assert self.uart_fd is not None
        logger.debug('%s: UART TX %s', self.name, data.hex())
        os.write(self.uart_fd, data)


_NODES = pytest.StashKey[list[Node]]()


@pytest.fixture(scope='session')
def build_dirs(required_build_dirs: list[str]) -> dict[str, Path]:
    """Build directories of the required applications, by scenario name."""
    return {Path(build_dir).name: Path(build_dir) for build_dir in required_build_dirs}


@pytest.fixture
def start_node(request: pytest.FixtureRequest) -> Iterator[Callable[..., Node]]:
    """Start native_sim nodes, which are stopped at the end of the test."""
    nodes: list[Node] = []
    request.node.stash[_NODES] = nodes

    def start(name: str, build_dir: Path, args: list[str], open_uart: bool = False) -> Node:
        node = Node(name, build_dir, args)
        nodes.append(node)
        node.start(open_uart=open_uart)
        return node

    yield start

    for node in nodes:
        node.stop()


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item: pytest.Item, call: pytest.CallInfo):
    """Add the last console lines of the nodes to the report of a failed test."""
    outcome = yield
    report = outcome.get_result()
    if report.when == 'call' and report.failed:
        for node in item.stash.get(_NODES, []):
            report.sections.append((f'{node.name} console (last lines)', node.console_tail()))
