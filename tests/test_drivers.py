"""Unit conversions of the hardware drivers, with the serial port replaced by
a fake one."""

import numpy as np
import pytest

pytest.importorskip("dynamixel_sdk")

from bam.dynamixel import dynamixel  # noqa: E402


class FakePacketHandler:
    """Records the writes, and answers reads with given bytes."""

    def __init__(self, answers=None):
        self.writes = []
        self.answers = list(answers or [])

    def write2ByteTxOnly(self, port, id, address, value):
        self.writes.append((address, value))

    def readTxRx(self, port, id, address, length):
        return self.answers.pop(0), 0, 0


def device(cls, answers=None):
    device = cls.__new__(cls)  # without opening a serial port
    device.id = 1
    device.portHandler = None
    device.packetHandler = FakePacketHandler(answers)
    return device


def test_xl320_position_round_trip():
    for raw in range(1024):
        rad = dynamixel.DynamixelXL320._raw_to_rad(raw)
        assert dynamixel.DynamixelXL320._rad_to_raw(rad) == raw


def test_xl320_goal_is_rounded():
    step = dynamixel.DynamixelXL320._raw_to_rad(513)
    assert dynamixel.DynamixelXL320._rad_to_raw(0.6 * step) == 513
    assert dynamixel.DynamixelXL320._rad_to_raw(0.4 * step) == 512
    assert dynamixel.DynamixelXL320._rad_to_raw(100.0) == 1023
    assert dynamixel.DynamixelXL320._rad_to_raw(-100.0) == 0


def test_mx_goal_is_rounded():
    mx = device(dynamixel.DynamixelActuatorV1)
    step = 2 * np.pi / 4096
    for position, raw in [(0.0, 2048), (0.6 * step, 2049), (0.4 * step, 2048)]:
        mx.set_goal_position(position)
        assert mx.packetHandler.writes[-1] == (dynamixel.ADDR_GOAL_POSITION, raw)


@pytest.mark.parametrize(
    "speed_raw, speed_rpm",
    [(0, 0.0), (10, 1.1), (1023, 112.53), (1024, 0.0), (1034, -1.1)],
)
def test_mx_speed_direction_bit(speed_raw, speed_rpm):
    data = [0, 8, speed_raw & 0xFF, speed_raw >> 8, 0, 0, 120, 30]
    mx = device(dynamixel.DynamixelActuatorV1, [data])
    reading = mx.read_data()
    assert reading["position"] == pytest.approx(0.0)
    assert reading["speed"] == pytest.approx(speed_rpm * 2 * np.pi / 60)
    assert reading["input_volts"] == pytest.approx(12.0)
    assert reading["temp"] == 30
