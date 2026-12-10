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

    def write1ByteTxOnly(self, port, id, address, value):
        self.writes.append((address, value))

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


def test_xl320_write_commands():
    xl320 = device(dynamixel.DynamixelXL320)
    xl320.set_torque(True)
    xl320.set_pid_gains(32, 1, 2)
    xl320.set_goal_position(0.0)
    xl320.set_led(1 | 4 | 8)  # bit 3 does not exist
    assert xl320.packetHandler.writes == [
        (dynamixel.XL320_ADDR_TORQUE_ENABLE, 1),
        (dynamixel.XL320_ADDR_P_GAIN, 32),
        (dynamixel.XL320_ADDR_I_GAIN, 1),
        (dynamixel.XL320_ADDR_D_GAIN, 2),
        (dynamixel.XL320_ADDR_GOAL_POSITION, 512),
        (dynamixel.XL320_ADDR_LED, 5),
    ]


@pytest.mark.parametrize(
    "rpm, raw", [(0.0, 0), (0.05, 1), (11.1, 100), (-11.1, 100), (1000.0, 1023)]
)
def test_xl320_moving_speed(rpm, raw):
    # 0 means maximum speed for the XL-320: a slow speed must not become 0
    xl320 = device(dynamixel.DynamixelXL320)
    xl320.set_moving_speed(rpm)
    assert xl320.packetHandler.writes[-1] == (dynamixel.XL320_ADDR_MOVING_SPEED, raw)


def test_xl320_read_data():
    # position 612 (100 steps), speed 1034 (clockwise 10), load 1050 (-26),
    # then 7.4 V and 35 degrees
    answers = [[612 & 0xFF, 612 >> 8, 1034 & 0xFF, 1034 >> 8, 1050 & 0xFF, 1050 >> 8], [74, 35]]
    xl320 = device(dynamixel.DynamixelXL320, answers)
    reading = xl320.read_data()
    assert reading["position"] == pytest.approx(dynamixel.DynamixelXL320._raw_to_rad(612))
    assert reading["speed"] == pytest.approx(-10 * 0.111 * 2 * np.pi / 60)
    assert reading["load"] == -26
    assert reading["input_volts"] == pytest.approx(7.4)
    assert reading["temp"] == 35


def test_mx_write_commands():
    mx = device(dynamixel.DynamixelActuatorV1)
    mx.set_torque(False)
    mx.set_p_gain(16)
    assert mx.packetHandler.writes == [
        (dynamixel.ADDR_TORQUE_ENABLE, 0),
        (dynamixel.ADDR_P_GAIN, 16),
    ]


def test_drivers_open_the_port(monkeypatch):
    import fake_hardware

    monkeypatch.setattr(dynamixel.sys, "platform", "linux")
    servo = fake_hardware.FakeServo(fake_hardware.FakeClock())
    monkeypatch.setattr(dynamixel, "PortHandler", fake_hardware.FakePortHandler)
    monkeypatch.setattr(dynamixel, "PacketHandler", fake_hardware.fake_packet_handler(servo))
    commands = []
    monkeypatch.setattr(dynamixel.os, "system", lambda c: commands.append(c) or 0)
    dynamixel.DynamixelXL320("/dev/fake", id=4)
    assert servo.protocol == 2.0 and commands == ["setserial /dev/fake low_latency"]
    dynamixel.DynamixelActuatorV1("/dev/fake")
    assert servo.protocol == 1.0

    monkeypatch.setattr(dynamixel.os, "system", lambda c: 1)
    with pytest.raises(Exception, match="low latency"):
        dynamixel.DynamixelXL320("/dev/fake")


@pytest.mark.parametrize("platform", ["win32", "darwin"])
def test_drivers_open_the_port_without_setserial(monkeypatch, platform):
    # setserial only exists on Linux: elsewhere, the port opens without it
    import fake_hardware

    servo = fake_hardware.FakeServo(fake_hardware.FakeClock())
    monkeypatch.setattr(dynamixel, "PortHandler", fake_hardware.FakePortHandler)
    monkeypatch.setattr(dynamixel, "PacketHandler", fake_hardware.fake_packet_handler(servo))
    monkeypatch.setattr(dynamixel.sys, "platform", platform)
    commands = []
    monkeypatch.setattr(dynamixel.os, "system", lambda c: commands.append(c) or 1)
    mx = dynamixel.DynamixelActuatorV1("COM3")
    xl320 = dynamixel.DynamixelXL320("COM3")
    assert commands == []
    assert mx.portHandler.port == xl320.portHandler.port == "COM3"
