# SPDX-FileCopyrightText: Copyright (c) 2026 LiQuiBit
# SPDX-License-Identifier: Apache-2.0

"""DASH7 over the emulated air: the sensor_push sample pushes a measurement to a gateway."""

import struct
from pathlib import Path

from sub_iot_node import (
    ALP_ITF_ID_D7ASP,
    ALP_OP_RETURN_FILE_DATA,
    ALP_OP_STATUS,
    FRAME_TYPE_ALP_DATA,
    FRAME_TYPE_REBOOTED,
    Frame,
    find_free_udp_ports,
    parse_alp,
)

GATEWAY = 'sample.modules.sub_iot.gateway'
SENSOR = 'sample.modules.sub_iot.sensor_push'

GATEWAY_DEVICE_ID = 1
SENSOR_DEVICE_ID = 2

# File the sensor pushes its measurement in, see the sensor_push sample
SENSOR_FILE_ID = 0x40


def pushed_file_data(frame: Frame) -> bool:
    if frame.type != FRAME_TYPE_ALP_DATA:
        return False
    try:
        actions = parse_alp(frame.payload)
    except ValueError:
        return False
    return any(
        action.op == ALP_OP_RETURN_FILE_DATA and action.file_id == SENSOR_FILE_ID
        for action in actions
    )


def test_sensor_push_reaches_gateway(build_dirs, start_node, tmp_path: Path):
    port = find_free_udp_ports(2)
    air = ['--sx127x-air-nodes=2', f'--sx127x-air-port={port}']

    gateway = start_node(
        'gateway',
        build_dirs[GATEWAY],
        [
            *air,
            '--sx127x-air-id=0',
            f'--device_id={GATEWAY_DEVICE_ID}',
            f'--seed={GATEWAY_DEVICE_ID}',
            f'--eeprom={tmp_path / "gateway.bin"}',
        ],
        open_uart=True,
    )
    assert gateway.wait_for_line(r'DASH7 gateway ready', timeout=10), 'Gateway did not start'

    rebooted = gateway.wait_for_frame(lambda f: f.type == FRAME_TYPE_REBOOTED, timeout=5)
    assert rebooted is not None, 'No rebooted frame from the gateway'
    assert rebooted.counter == 1
    assert len(rebooted.payload) == 1

    sensor = start_node(
        'sensor',
        build_dirs[SENSOR],
        [
            *air,
            '--sx127x-air-id=1',
            f'--device_id={SENSOR_DEVICE_ID}',
            f'--seed={SENSOR_DEVICE_ID}',
            f'--eeprom={tmp_path / "sensor.bin"}',
        ],
    )
    assert sensor.wait_for_line(r'DASH7 sensor ready', timeout=10), 'Sensor did not start'

    pushed = sensor.wait_for_line(r'Pushing measurement (-?\d+)', timeout=10)
    assert pushed, 'Sensor did not push a measurement'
    measurement = struct.pack('>h', int(pushed.group(1)))

    # The gateway forwards the unsolicited command to its host
    frame = gateway.wait_for_frame(pushed_file_data, timeout=20)
    assert frame is not None, 'Pushed file data not forwarded on the gateway serial interface'
    actions = parse_alp(frame.payload)

    file_data = [a for a in actions if a.op == ALP_OP_RETURN_FILE_DATA]
    assert len(file_data) == 1
    assert file_data[0].offset == 0
    assert file_data[0].data == measurement

    # The D7AP interface status identifies the sensor by its UID
    status = [a for a in actions if a.op == ALP_OP_STATUS and a.itf_id == ALP_ITF_ID_D7ASP]
    assert len(status) == 1, 'No D7AP interface status'
    assert SENSOR_DEVICE_ID.to_bytes(8, 'big') in status[0].data, 'Sensor UID not reported'

    assert gateway.wait_for_line(r'Command received from interface 0xd7', timeout=5)

    # The gateway answers the request of the sensor
    acked = sensor.wait_for_line(r'Push with tag \d+ (not )?acknowledged', timeout=20)
    assert acked, 'Sensor command did not complete'
    assert acked.group(1) is None, 'Push not acknowledged'
