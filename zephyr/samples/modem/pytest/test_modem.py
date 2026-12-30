# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

"""The modem sample answers ALP commands received on its serial modem interface."""

from pathlib import Path

import pytest
from sub_iot_node import (
    ALP_OP_READ_FILE_DATA,
    ALP_OP_REQUEST_TAG,
    ALP_OP_RESPONSE_TAG,
    ALP_OP_RETURN_FILE_DATA,
    FRAME_TYPE_ALP_DATA,
    FRAME_TYPE_PING_REQUEST,
    FRAME_TYPE_PING_RESPONSE,
    FRAME_TYPE_REBOOTED,
    encode_frame,
    parse_alp,
)

MODEM = 'sample.modules.sub_iot.modem'

DEVICE_ID = 0x00C0FFEE
UID_FILE_ID = 0x00
UID_SIZE = 8
ACCESS_PROFILE_FILE_ID = 0x20

# The length field of a frame is one byte
MAX_PAYLOAD = 255

# EOP flag of the request and response tag actions: a tag response at the end of the command
ALP_CTRL_EOP = 0x80
ALP_CTRL_ERR = 0x40


def test_modem_reads_uid(build_dirs, start_node, tmp_path: Path):
    uid = DEVICE_ID.to_bytes(UID_SIZE, 'big')
    tag = 0x5A

    modem = start_node(
        'modem',
        build_dirs[MODEM],
        [f'--device_id={DEVICE_ID}', f'--eeprom={tmp_path / "modem.bin"}'],
        open_uart=True,
    )
    ready = modem.wait_for_line(r'DASH7 modem ready, UID ([0-9a-f]{16})', timeout=10)
    assert ready, 'Modem did not start'
    assert ready.group(1) == uid.hex()

    rebooted = modem.wait_for_frame(lambda f: f.type == FRAME_TYPE_REBOOTED, timeout=5)
    assert rebooted is not None, 'No rebooted frame from the modem'
    assert rebooted.counter == 1

    # Ping
    modem.send(encode_frame(1, FRAME_TYPE_PING_REQUEST, bytes([0x01])))
    pong = modem.wait_for_frame(lambda f: f.type == FRAME_TYPE_PING_RESPONSE, timeout=5)
    assert pong is not None, 'No ping response'
    assert pong.payload == bytes([0x02])

    # Tagged read of the UID file, then of its last four bytes
    request = bytes(
        [
            ALP_OP_REQUEST_TAG | ALP_CTRL_EOP,
            tag,
            ALP_OP_READ_FILE_DATA,
            UID_FILE_ID,
            0,
            UID_SIZE,
            ALP_OP_READ_FILE_DATA,
            UID_FILE_ID,
            4,
            4,
        ]
    )
    modem.send(encode_frame(2, FRAME_TYPE_ALP_DATA, request))

    response = modem.wait_for_frame(lambda f: f.type == FRAME_TYPE_ALP_DATA, timeout=5)
    assert response is not None, 'No response to the read request'
    actions = parse_alp(response.payload)

    file_data = [a for a in actions if a.op == ALP_OP_RETURN_FILE_DATA]
    assert [(a.file_id, a.offset, a.data) for a in file_data] == [
        (UID_FILE_ID, 0, uid),
        (UID_FILE_ID, 4, uid[4:]),
    ]

    tags = [a for a in actions if a.op == ALP_OP_RESPONSE_TAG]
    assert len(tags) == 1, 'No tag response'
    assert tags[0].tag_id == tag
    assert tags[0].ctrl & ALP_CTRL_EOP, 'Response not complete'
    assert not tags[0].ctrl & ALP_CTRL_ERR, 'Request failed'


def start_modem(build_dirs, start_node, tmp_path: Path):
    modem = start_node(
        'modem',
        build_dirs[MODEM],
        [f'--device_id={DEVICE_ID}', f'--eeprom={tmp_path / "modem.bin"}'],
        open_uart=True,
    )
    assert modem.wait_for_frame(lambda f: f.type == FRAME_TYPE_REBOOTED, timeout=10)
    return modem


def read_request(tag: int, length: int) -> bytes:
    """Tagged request to read the start of 4 files, whose response has the given length."""
    # The response has a tag of 2 bytes, and 4 bytes before the data of each file
    data_size = length - 2 - 4 * 4
    request = bytes([ALP_OP_REQUEST_TAG | ALP_CTRL_EOP, tag])
    for i in range(4):
        size = (data_size + i) // 4
        request += bytes([ALP_OP_READ_FILE_DATA, ACCESS_PROFILE_FILE_ID + i, 0, size])
    return request


def response_to(tag: int):
    def match(frame):
        return frame.type == FRAME_TYPE_ALP_DATA and any(
            a.op == ALP_OP_RESPONSE_TAG and a.tag_id == tag for a in parse_alp(frame.payload)
        )

    return match


@pytest.mark.parametrize('length', [248, 249, MAX_PAYLOAD])
def test_modem_long_response(build_dirs, start_node, tmp_path: Path, length: int):
    modem = start_modem(build_dirs, start_node, tmp_path)

    modem.send(encode_frame(1, FRAME_TYPE_ALP_DATA, read_request(1, length)))
    response = modem.wait_for_frame(response_to(1), timeout=5)
    assert response is not None, 'No response'
    assert len(response.payload) == length


def test_modem_queued_requests(build_dirs, start_node, tmp_path: Path):
    """A host does not have to wait for a response before its next request."""
    modem = start_modem(build_dirs, start_node, tmp_path)

    tags = range(1, 9)
    modem.send(
        b''.join(encode_frame(tag, FRAME_TYPE_ALP_DATA, read_request(tag, 200)) for tag in tags)
    )
    for tag in tags:
        response = modem.wait_for_frame(response_to(tag), timeout=5)
        assert response is not None, f'No response to request {tag}'
        assert len(response.payload) == 200


def test_modem_truncated_request(build_dirs, start_node, tmp_path: Path):
    """A request which stops halfway does not hold the next one for ever."""
    modem = start_modem(build_dirs, start_node, tmp_path)

    modem.send(encode_frame(1, FRAME_TYPE_ALP_DATA, bytes(MAX_PAYLOAD))[:20])
    modem.send(encode_frame(2, FRAME_TYPE_ALP_DATA, read_request(2, 50)))
    assert modem.wait_for_frame(response_to(2), timeout=5), 'No response'
