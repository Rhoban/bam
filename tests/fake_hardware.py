"""Fake hardware, to run the recorders without servos.

- FakeClock replaces time.time and time.sleep: time advances by one
  millisecond at each reading, and by the requested duration at each sleep, so
  that a 6 s recording runs in a fraction of a second.
- FakeServo is a joint that follows its goal with a first-order lag when
  powered, and falls back towards 0 when not.
- The fake drivers expose a FakeServo with the API each recorder uses: pypot's
  FeetechSTS3215IO, rustypot's Xl330PyController, the eRob etherban Client,
  and a serial port for bam.dynamixel.dynamixel (dynamixel_sdk).
"""

import math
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
    """A PacketHandler class answering with the state of servo, encoded as in the
    MX control table (protocol 1.0)."""

    class FakePacketHandler:
        def __init__(self, protocol):
            servo.protocol = protocol

        def write1ByteTxOnly(self, port, id, address, value):
            servo.update()
            if address == 24:  # torque enable
                servo.torque = bool(value)

        def write2ByteTxOnly(self, port, id, address, value):
            servo.update()
            if address == 30:  # goal position, 12 bits
                servo.goal = 2 * math.pi * (value / 4096 - 0.5)
            elif address == 28:  # P gain
                servo.kp = value

        def readTxRx(self, port, id, address, length):
            servo.update()
            raw = round(4096 * (servo.position / (2 * math.pi) + 0.5))
            rpm = servo.speed * 60 / (2 * math.pi) / 0.11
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
