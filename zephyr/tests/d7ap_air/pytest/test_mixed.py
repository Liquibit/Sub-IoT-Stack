# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

"""DASH7 over the emulated air between a device with an SX1262 and one with an SX1276."""

import pytest
from sub_iot_node import (
    ALP_ITF_ID_D7ASP,
    ALP_OP_FORWARD,
    ALP_OP_READ_FILE_DATA,
    ALP_OP_REQUEST_TAG,
    ALP_OP_RESPONSE_TAG,
    ALP_OP_RETURN_FILE_DATA,
    ALP_OP_STATUS,
    FRAME_TYPE_ALP_DATA,
    FRAME_TYPE_REBOOTED,
    AlpAction,
    Node,
    encode_frame,
    find_free_udp_ports,
    parse_alp,
)

NODES = {
    'sx1262': ('sub_iot.d7ap_air.node_sx1262', 0x1262),
    'sx1276': ('sub_iot.d7ap_air.node_sx1276', 0x1276),
}

# Access classes of the default file system. A device that scans in the background is reached
# with a flood of background frames, which announces the request.
ACCESS_CLASSES = {'foreground': 0x01, 'background': 0x11}

# Channels of the 868 MHz band: low rate, and LoRa
CHANNEL_HEADERS = {'pn9': 0x30, 'fec': 0x32, 'lora_pn9': 0x34, 'lora_fec': 0x36}

# How the devices scan, and the coding. No device can be woken up with LoRa.
CASES = [
    (scan, coding)
    for scan in ACCESS_CLASSES
    for coding in CHANNEL_HEADERS
    if scan == 'foreground' or not coding.startswith('lora')
]

UID_FILE_ID = 0x00
UID_SIZE = 8
ACCESS_PROFILE_FILE_ID = 0x20

# No file of the devices: they forward its data to their host
DATA_FILE_ID = 0x50

RESP_MODE_PREFERRED = 6
ID_TYPE_NBID = 0
ID_TYPE_NOID = 1

ALP_CTRL_EOP = 0x80
ALP_CTRL_ERR = 0x40

# Data of a long request. After a background frame, the stack waits 200 ticks (195 ms) for the end
# of the foreground frame. At the low rate, a FEC coded request with more data does not fit.
DATA_SIZES = {'foreground': 180, 'background': 60}

# A LoRa packet holds a FEC coded frame of at most 124 bytes, headers included
LORA_FEC_DATA_SIZE = 80

# Bytes read from each of the 3 access profiles
PROFILE_SIZE = 58
LORA_FEC_PROFILE_SIZE = 25

# The stack answers at a random time in the response period, about 10 s for the first request of
# a dialog
ANSWER_TIMEOUT = 20


def alp_length(value: int) -> bytes:
    return bytes([value]) if value < 0x40 else bytes([0x40, value])


def alp_commands(node: Node) -> list[list[AlpAction]]:
    return [parse_alp(f.payload) for f in list(node.frames) if f.type == FRAME_TYPE_ALP_DATA]


def broadcast_addressee(access_class: int, coding: str) -> bytes:
    """Return the addressee of a request to any device.

    The response period without a number of devices is for 32 of them: about 30 s with LoRa, and
    twice that with FEC.
    """
    if coding.startswith('lora'):
        return bytes([ID_TYPE_NBID << 4, access_class, 1])
    return bytes([ID_TYPE_NOID << 4, access_class])


def send_request(node: Node, tag: int, addressee: bytes, actions: bytes) -> None:
    """Have a device send ALP actions to the other one, and ask for an answer."""
    forward = bytes([ALP_OP_FORWARD, ALP_ITF_ID_D7ASP, RESP_MODE_PREFERRED, 0]) + addressee
    command = bytes([ALP_OP_REQUEST_TAG | ALP_CTRL_EOP, tag]) + forward + actions
    node.send(encode_frame(tag, FRAME_TYPE_ALP_DATA, command))


def wait_for_answer(node: Node, tag: int) -> list[AlpAction]:
    """Return the actions of the answers to a request, once it is complete."""

    def completes(frame) -> bool:
        return frame.type == FRAME_TYPE_ALP_DATA and any(
            a.op == ALP_OP_RESPONSE_TAG and a.tag_id == tag and a.ctrl & ALP_CTRL_EOP
            for a in parse_alp(frame.payload)
        )

    assert node.wait_for_frame(completes, ANSWER_TIMEOUT), f'{node.name}: request not completed'
    actions = [
        action
        for command in alp_commands(node)
        if any(a.op == ALP_OP_RESPONSE_TAG and a.tag_id == tag for a in command)
        for action in command
    ]
    tags = [a for a in actions if a.op == ALP_OP_RESPONSE_TAG]
    assert not any(a.ctrl & ALP_CTRL_ERR for a in tags), f'{node.name}: request failed'
    return actions


def answered(actions: list[AlpAction]) -> bool:
    """Tell whether an answer came over the air: the status of the end of a request is empty."""
    return any(
        a.op == ALP_OP_STATUS and a.itf_id == ALP_ITF_ID_D7ASP and len(a.data) > 0 for a in actions
    )


def file_data(actions: list[AlpAction]) -> list[tuple[int, bytes]]:
    return [(a.file_id, a.data) for a in actions if a.op == ALP_OP_RETURN_FILE_DATA]


@pytest.mark.parametrize('scan, coding', CASES)
def test_requests(build_dirs, start_node, scan: str, coding: str):
    port = find_free_udp_ports(len(NODES))
    access_class = ACCESS_CLASSES[scan]
    addressee = broadcast_addressee(access_class, coding)
    data_size = DATA_SIZES[scan]
    profile_size = PROFILE_SIZE
    if coding == 'lora_fec':
        data_size = LORA_FEC_DATA_SIZE
        profile_size = LORA_FEC_PROFILE_SIZE
    nodes = {}

    for air_id, (radio, (application, device_id)) in enumerate(NODES.items()):
        node = start_node(
            radio,
            build_dirs[application],
            [
                f'--sx127x-air-nodes={len(NODES)}',
                f'--sx127x-air-port={port}',
                f'--sx127x-air-id={air_id}',
                f'--device_id={device_id}',
                f'--seed={device_id}',
                f'--access-class={access_class}',
                f'--channel-header={CHANNEL_HEADERS[coding]}',
            ],
            open_uart=True,
        )
        nodes[radio] = node

    for node in nodes.values():
        assert node.wait_for_line(r'DASH7 node ready', timeout=10), f'{node.name} did not start'
        assert node.wait_for_frame(lambda f: f.type == FRAME_TYPE_REBOOTED, timeout=5)

    tag = 0
    for radio, other in (('sx1262', 'sx1276'), ('sx1276', 'sx1262')):
        node = nodes[radio]
        device_id = NODES[other][1]

        # A short request with a short answer
        tag += 1
        read_uid = bytes([ALP_OP_READ_FILE_DATA, UID_FILE_ID, 0, UID_SIZE])
        send_request(node, tag, addressee, read_uid)
        answer = wait_for_answer(node, tag)
        assert answered(answer)
        assert file_data(answer) == [(UID_FILE_ID, device_id.to_bytes(UID_SIZE, 'big'))]

        # A long answer: at the low rate with FEC, it is longer than the buffer of either radio
        tag += 1
        read_profiles = b''.join(
            bytes([ALP_OP_READ_FILE_DATA, ACCESS_PROFILE_FILE_ID + i, 0, profile_size])
            for i in range(3)
        )
        send_request(node, tag, addressee, read_profiles)
        answer = wait_for_answer(node, tag)
        assert answered(answer)
        profiles = file_data(answer)
        assert [file_id for file_id, _ in profiles] == [
            ACCESS_PROFILE_FILE_ID + i for i in range(3)
        ]
        for _, data in profiles:
            assert len(data) == profile_size
            assert data[0] == CHANNEL_HEADERS[coding]

        # A long request, which is acknowledged
        tag += 1
        data = bytes((tag * 31 + i * 7) & 0xFF for i in range(data_size))
        send_request(
            node,
            tag,
            addressee,
            bytes([ALP_OP_RETURN_FILE_DATA, DATA_FILE_ID, 0]) + alp_length(len(data)) + data,
        )
        assert answered(wait_for_answer(node, tag))
        received = [d for command in alp_commands(nodes[other]) for d in file_data(command)]
        assert (DATA_FILE_ID, data) in received, f'{other}: data not received'

    for node in nodes.values():
        errors = [line for line in node.lines if '<err>' in line or '<wrn>' in line]
        assert not errors, f'{node.name}: {errors}'
