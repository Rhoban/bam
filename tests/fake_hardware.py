"""Fake hardware, to run the recorders without servos.

- FakeClock replaces time.time and time.sleep: time advances by one
  millisecond at each reading, and by the requested duration at each sleep, so
  that a 6 s recording runs in a fraction of a second.
- FakeServo is a joint that follows its goal with a first-order lag when
  powered, and falls back towards 0 when not.
- The fake drivers expose a FakeServo with the API each recorder uses: pypot's
  FeetechSTS3215IO, rustypot's Xl330PyController, the eRob etherban Client,
  a serial port for bam.dynamixel.dynamixel (dynamixel_sdk), and one for
  bam.unitree.digital_servo (pyserial).
"""

import math
import struct
import types


class FakeClock:
    def __init__(self):
        self.now = 1000.0

    def time(self):
        self.now += 0.001
        return self.now

    def sleep(self, duration):
        self.now += duration


class FakeServo:
    TIME_CONSTANT = 0.05  # [s]

    def __init__(self, clock):
        self.clock = clock
        self.position = 0.0  # [rad]
        self.speed = 0.0  # [rad/s]
        self.goal = 0.0
        self.torque = False
        self.kp = None
        self.last = clock.now

    def update(self):
        dt = self.clock.now - self.last
        self.last = self.clock.now
        target = self.goal if self.torque else 0.0
        previous = self.position
        self.position += (target - self.position) * (
            1.0 - math.exp(-dt / self.TIME_CONSTANT)
        )
        self.speed = (self.position - previous) / dt if dt > 0 else 0.0


# ── pypot (Feetech STS3215) ─────────────────────────────────────────────────


def fake_pypot(servo, acceleration=254, maximum_acceleration=254):
    class FeetechSTS3215IO:
        def __init__(self, port):
            self.port = port
            servo.port = port

        def set_mode(self, modes):
            servo.ids = set(modes)

        def set_goal_position(self, goals):
            ((servo.id, goal),) = goals.items()
            servo.update()
            servo.goal = math.radians(goal)

        def enable_torque(self, ids):
            servo.update()
            servo.torque = True

        def disable_torque(self, ids):
            servo.update()
            servo.torque = False

        def set_P_coefficient(self, gains):
            servo.kp = list(gains.values())[0]

        def set_D_coefficient(self, gains):
            pass

        def get_acceleration(self, ids):
            return [acceleration]

        def get_maximum_acceleration(self, ids):
            return [maximum_acceleration]

        def get_present_position(self, ids):
            servo.update()
            return [math.degrees(servo.position)]

        def get_present_speed(self, ids):
            return [math.degrees(servo.speed)]

        def get_present_voltage(self, ids):
            return [121]  # 0.1 V

    feetech = types.ModuleType("pypot.feetech")
    feetech.FeetechSTS3215IO = FeetechSTS3215IO
    pypot = types.ModuleType("pypot")
    pypot.feetech = feetech
    return {"pypot": pypot, "pypot.feetech": feetech}


# ── rustypot (Dynamixel XL330) ──────────────────────────────────────────────


def fake_rustypot(servo):
    class Xl330PyController:
        def __init__(self, port, baudrate, timeout):
            servo.port = port

        def write_goal_position(self, id, position):
            servo.update()
            servo.goal = position

        def write_torque_enable(self, id, enable):
            servo.update()
            servo.torque = bool(enable)

        def write_position_p_gain(self, id, kp):
            servo.kp = kp

        def write_position_d_gain(self, id, kd):
            servo.kd = kd

        def read_present_position(self, id):
            servo.update()
            return [servo.position]

        def read_present_velocity(self, id):
            return [servo.speed / (0.229 * 2.0 * math.pi / 60.0)]

        def read_present_pwm(self, id):
            return [100]

        def read_present_input_voltage(self, id):
            return [75]

        def read_present_temperature(self, id):
            return [30]

    rustypot = types.ModuleType("rustypot")
    rustypot.Xl330PyController = Xl330PyController
    return {"rustypot": rustypot}


# ── dynamixel_sdk serial port (Dynamixel protocol 1.0, MX series) ───────────


class FakePortHandler:
    def __init__(self, port):
        self.port = port

    def openPort(self):
        return True

    def setBaudRate(self, baudrate):
        return True


def fake_packet_handler(servo):
    """A PacketHandler class answering with the state of servo, encoded as in
    the control table of the MX series (protocol 1.0) or of the XL-320
    (protocol 2.0)."""

    class FakePacketHandler:
        def __init__(self, protocol):
            servo.protocol = protocol

        @property
        def xl320(self):
            return servo.protocol == 2.0

        def write1ByteTxOnly(self, port, id, address, value):
            servo.update()
            if address == 24:  # torque enable, same address on both
                servo.torque = bool(value)
            elif self.xl320 and address == 29:  # P gain
                servo.kp = value

        def write2ByteTxOnly(self, port, id, address, value):
            servo.update()
            if address == 30 and self.xl320:  # goal, 10 bits over 300 degrees
                servo.goal = (value - 512) * math.radians(300) / 1023
            elif address == 30:  # goal, 12 bits over a turn
                servo.goal = 2 * math.pi * (value / 4096 - 0.5)
            elif address == 28 and not self.xl320:  # P gain
                servo.kp = value

        def readTxRx(self, port, id, address, length):
            servo.update()
            if self.xl320 and address == 45:  # voltage, temperature
                return [74, 30][:length], 0, 0
            if self.xl320:
                raw = round(servo.position * 1023 / math.radians(300) + 512)
                unit = 0.111
            else:
                raw = round(4096 * (servo.position / (2 * math.pi) + 0.5))
                unit = 0.11
            rpm = servo.speed * 60 / (2 * math.pi) / unit
            speed = min(1023, round(abs(rpm))) + (1024 if rpm < 0 else 0)
            data = [raw & 0xFF, raw >> 8, speed & 0xFF, speed >> 8, 0, 0, 120, 30]
            return data[:length], 0, 0

    return FakePacketHandler


# ── eRob (etherban client) ──────────────────────────────────────────────────


def fake_etherban(servo):
    class Client:
        def __init__(self, host):
            servo.host = host
            self.current = 0.0

        def run_background(self):
            pass

        def wait_stability(self, index):
            pass

        def goto_safe(self, index, target):
            servo.goal = target
            servo.torque = True
            servo.position = target

        def position_control(self, index, target, velocity, kp, damping):
            servo.update()
            servo.goal = target
            servo.torque = True
            self.current = kp * (target - servo.position)

        def set_order(self, index, mode, value):
            servo.update()
            servo.torque = mode != "torque" or value != 0.0
            self.current = value

        def sync(self):
            pass

        def get_statuses(self):
            servo.update()
            return {
                0: {
                    "position": servo.position,
                    "velocity": servo.speed,
                    "torque_demand": 0.0,
                    "current": self.current,
                }
            }

        def stop(self):
            servo.stopped = True

    module = types.ModuleType("bam.erob.etherban")
    module.Client = Client
    return {"bam.erob.etherban": module}


# ── pyserial (Unitree J288 and S288 digital servos) ─────────────────────────


def fake_serial(servo, rotor_zero=2.0, encoder_zero=1.0):
    """A serial module whose port answers the command frames of
    bam.unitree.digital_servo with the state of servo. The arm hangs at
    rotor_zero on the multi-turn rotor position, which is relative to power-up,
    and at encoder_zero on the absolute output encoder [rad]."""
    from bam.unitree import digital_servo as protocol

    turn = 2 * math.pi

    class Serial:
        is_open = True

        def __init__(self, port, baudrate, timeout):
            servo.port = port

        def reset_input_buffer(self):
            pass

        def write(self, frame):
            assert frame[:2] == b"\xfe\xee"
            assert struct.unpack("<I", frame[16:])[0] == protocol.crc32(frame[:16])
            _, _, position, kp, _ = struct.unpack("<hhihh", frame[4:16])
            servo.update()
            # The reply gives the state before the command is applied: the id
            # and mode (timeout bit clear), temperatures, supply (0.5 V units),
            # torque, speed, rotor position, faults and output encoder (13 bits)
            body = struct.pack(
                "<BbBBhhiIHxx",
                frame[2] & 0x7F,
                30,
                35,
                50,
                0,
                round(servo.speed / protocol.SPEED_STEP),
                round(
                    (servo.position + rotor_zero) * protocol.GEAR_RATIO * 32768 / turn
                ),
                0,
                round((servo.position + encoder_zero) % turn * 8192 / turn) % 8192,
            )
            self.reply = b"\xfc\xee" + body + struct.pack("<I", protocol.crc32(body))
            servo.torque = (frame[2] >> 4) & 0x07 == protocol.MODE_FOC
            servo.goal = position * turn / 32768 / protocol.GEAR_RATIO - rotor_zero
            servo.kp = kp * protocol.KP_STEP

        def read(self, size):
            return self.reply

        def close(self):
            self.is_open = False

    module = types.ModuleType("serial")
    module.Serial = Serial
    return {"serial": module}
