# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

"""The modem sample answers ALP commands received on its serial modem interface."""

from pathlib import Path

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
