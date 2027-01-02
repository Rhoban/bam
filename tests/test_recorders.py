"""The recorders, run end to end on fake hardware (see fake_hardware.py): the
logs they write must go through bam.process and load in a simulation."""

import json
import runpy
import sys
import time

import numpy as np
import pytest

import fake_hardware
from bam import simulate
from bam.logs import Logs
from bam.model import load_model
from bam.trajectory import trajectories


@pytest.fixture
def clock(monkeypatch):
    clock = fake_hardware.FakeClock()
    monkeypatch.setattr(time, "time", clock.time)
    monkeypatch.setattr(time, "sleep", clock.sleep)
    return clock


@pytest.fixture
def servo(clock):
    return fake_hardware.FakeServo(clock)


def run_module(monkeypatch, module, *args):
    monkeypatch.setattr(sys, "argv", [module, *args])
    runpy.run_module(module, run_name="__main__")


def recorded_log(logdir):
    (path,) = logdir.glob("*.json")
    return json.load(open(path))


def check_pipeline(tmp_path, monkeypatch, raw, motor):
    """bam.process the raw logs, load them with Logs and roll them out."""
    processed = tmp_path / "processed"
    processed.mkdir()
    run_module(monkeypatch, "bam.process", "--raw", str(raw), "--logdir", str(processed))
    (log,) = Logs(str(processed)).logs
    model = load_model(motor_name=motor, model="m6")
    positions, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    assert np.all(np.isfinite(positions))
    return log


def check_entries(log, trajectory):
    entries = log["entries"]
    times = [e["timestamp"] for e in entries]
    assert np.all(np.diff(times) > 0)
    assert times[-1] == pytest.approx(trajectories[trajectory].duration, abs=0.01)
    for entry in entries:
        for key in ("position", "speed", "goal_position", "torque_enable"):
            assert key in entry
    # The fake servo follows its goal
    goals = np.array([e["goal_position"] for e in entries])
    positions = np.array([e["position"] for e in entries])
    enabled = np.array([e["torque_enable"] for e in entries])
    assert np.mean(np.abs(goals - positions)[enabled]) < 0.1


@pytest.mark.parametrize("trajectory", ["sin_sin", "lift_and_drop"])
def test_feetech_recorder(tmp_path, monkeypatch, servo, trajectory):
    for name, module in fake_hardware.fake_pypot(servo, 0, 50).items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setitem(sys.modules, "rustypot", fake_hardware.fake_rustypot(servo)["rustypot"])
    raw = tmp_path / "raw"
    run_module(
        monkeypatch, "bam.feetech.record",
        "--mass", "0.2", "--arm_mass", "0.01", "--length", "0.15", "--vin", "12",
        "--logdir", str(raw), "--trajectory", trajectory, "--motor", "sts3215",
        "--kp", "16", "--id", "3", "--port", "/dev/fake",
    )  # fmt: skip

    assert servo.port == "/dev/fake" and servo.id == 3 and servo.kp == 16
    log = recorded_log(raw)
    assert {k: log[k] for k in ("mass", "arm_mass", "length", "kp", "vin")} == {
        "mass": 0.2, "arm_mass": 0.01, "length": 0.15, "kp": 16, "vin": 12.0,
    }  # fmt: skip
    assert (log["acceleration"], log["maximum_acceleration"]) == (0, 50)
    check_entries(log, trajectory)
    # After the recording the servo is brought back to 0 and released
    assert abs(servo.goal) < 1e-9 and not servo.torque

    log = check_pipeline(tmp_path, monkeypatch, raw, "feetech_sts3215_12V")
    # The registers of the log enable the acceleration profile
    model = load_model(motor_name="feetech_sts3215_12V", model="m6")
    model.actuator.load_log(log)
    assert model.actuator.profile_acceleration == pytest.approx(
        50 * model.actuator.ACCELERATION_UNIT
    )


def test_feetech_recorder_requires_vin(tmp_path, monkeypatch, servo):
    for name, module in fake_hardware.fake_pypot(servo).items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setitem(sys.modules, "rustypot", fake_hardware.fake_rustypot(servo)["rustypot"])
    with pytest.raises(SystemExit):
        run_module(
            monkeypatch, "bam.feetech.record", "--mass", "0.2", "--length", "0.15",
            "--logdir", str(tmp_path), "--motor", "sts3215", "--id", "1",
        )  # fmt: skip


IDENTIFICATION_TRAJECTORIES = ["sin_sin", "lift_and_drop", "up_and_down", "sin_time_square"]


def record_xl330(
    monkeypatch, servo, logdir, motor, trajectory, *args, kp=400, mass=0.1
):
    monkeypatch.setitem(sys.modules, "rustypot", fake_hardware.fake_rustypot(servo)["rustypot"])
    run_module(
        monkeypatch, "bam.dynamixel.record",
        "--mass", str(mass), "--arm-mass", "0.01", "--length", "0.1", "--vin", "7.5",
        "--logdir", str(logdir), "--trajectory", trajectory, "--motor", motor,
        "--kp", str(kp), "--port", "/dev/fake", *args,
    )  # fmt: skip


def test_xl330_recorder_d_gain(tmp_path, monkeypatch, servo):
    raw = tmp_path / "raw"
    raw.mkdir()
    record_xl330(monkeypatch, servo, raw, "xl330i", "sin_sin", "--kd", "570")
    assert servo.kd == 570
    assert recorded_log(raw)["kd"] == 570
    # xl330 (position mode) has no D term in its model, so --kd is refused
    with pytest.raises(SystemExit):
        record_xl330(monkeypatch, servo, raw, "xl330", "sin_sin", "--kd", "570")


@pytest.mark.parametrize("motor", ["xl330", "xl330i"])
@pytest.mark.parametrize("trajectory", IDENTIFICATION_TRAJECTORIES)
def test_dynamixel_xl330_recorder(tmp_path, monkeypatch, servo, motor, trajectory):
    # The XL330 (position and current-based position modes) goes through rustypot
    raw = tmp_path / "raw"
    raw.mkdir()
    record_xl330(monkeypatch, servo, raw, motor, trajectory)
    assert servo.port == "/dev/fake" and servo.kp == 400 and servo.kd == 0
    log = recorded_log(raw)
    assert log.get("kd") == (0 if motor == "xl330i" else None)
    assert (log["vin"], log["arm-mass"], log["motor"]) == (7.5, 0.01, motor)
    if trajectory != "sin_time_square":  # too fast for the fake servo's lag
        check_entries(log, trajectory)
    assert not servo.torque

    log = check_pipeline(tmp_path, monkeypatch, raw, "xl330")
    # Logs reads the hyphenated arm mass written by this recorder
    assert log["arm_mass"] == 0.01


def test_xl330_identification_end_to_end(tmp_path, monkeypatch, clock):
    # Record a small XL330 session on fake hardware, process it, fit a model and
    # score it: the whole identification pipeline of the documentation
    pytest.importorskip("optuna")
    import subprocess

    raw = tmp_path / "raw"
    raw.mkdir()
    for kp in (100, 400):
        for trajectory in IDENTIFICATION_TRAJECTORIES:
            # The recorder names its file after the wall-clock second: record
            # each run in its own directory, then gather them
            run_dir = tmp_path / f"{trajectory}_{kp}"
            run_dir.mkdir()
            servo = fake_hardware.FakeServo(clock)
            record_xl330(monkeypatch, servo, run_dir, "xl330", trajectory, kp=kp)
            (path,) = run_dir.glob("*.json")
            path.rename(raw / f"{trajectory}_{kp}.json")
    assert len(list(raw.glob("*.json"))) == 8

    processed = tmp_path / "processed"
    processed.mkdir()
    run_module(monkeypatch, "bam.process", "--raw", str(raw), "--logdir", str(processed))

    def run(*args):
        from conftest import subprocess_env

        result = subprocess.run(
            [sys.executable, "-m", *args], cwd=tmp_path, capture_output=True,
            text=True, env=subprocess_env(),
        )  # fmt: skip
        assert result.returncode == 0, result.stdout + result.stderr

    params = tmp_path / "params.json"
    run(
        "bam.fit", "--logdir", str(processed), "--actuator", "xl330", "--model", "m1",
        "--trials", "20", "--validation_kp", "100", "--output", str(params),
    )  # fmt: skip
    assert json.load(open(params))["actuator"] == "xl330"
    run(
        "bam.mae", "--params", str(params), "--logdir", str(processed),
        "--json", str(tmp_path / "mae.json"),
    )  # fmt: skip
    mae = json.load(open(tmp_path / "mae.json"))["params"]
    assert len(mae["per_log"]) == 8 and np.isfinite(mae["mean"])


@pytest.mark.parametrize(
    "motor, protocol, volts", [("mx64", 1.0, 12.0), ("xl320", 2.0, 7.4)]
)
def test_dynamixel_recorder(tmp_path, monkeypatch, servo, motor, protocol, volts):
    # The MX series speak protocol 1.0, the XL-320 protocol 2.0 with its own
    # control table
    pytest.importorskip("dynamixel_sdk")
    from bam.dynamixel import dynamixel

    monkeypatch.setattr(dynamixel, "PortHandler", fake_hardware.FakePortHandler)
    monkeypatch.setattr(dynamixel, "PacketHandler", fake_hardware.fake_packet_handler(servo))
    monkeypatch.setattr(dynamixel.os, "system", lambda command: 0)  # setserial
    raw = tmp_path / "raw"
    raw.mkdir()
    run_module(
        monkeypatch, "bam.dynamixel.record",
        "--mass", "0.2", "--arm-mass", "0.02", "--length", "0.15", "--vin", "7.5",
        "--logdir", str(raw), "--trajectory", "up_and_down", "--motor", motor,
        "--kp", "16",
    )  # fmt: skip
    assert servo.protocol == protocol and servo.kp == 16
    log = recorded_log(raw)
    check_entries(log, "up_and_down")
    assert log["entries"][0]["input_volts"] == volts
    assert not servo.torque
    check_pipeline(tmp_path, monkeypatch, raw, motor)


def test_erob_recorder(tmp_path, monkeypatch, servo):
    for name, module in fake_hardware.fake_etherban(servo).items():
        monkeypatch.setitem(sys.modules, name, module)
    raw = tmp_path / "raw"
    raw.mkdir()
    run_module(
        monkeypatch, "bam.erob.record",
        "--offset", "0.3", "--mass", "5", "--arm_mass", "0.5", "--length", "0.5",
        "--vin", "48", "--logdir", str(raw), "--trajectory", "up_and_down",
        "--motor", "erob80_50", "--kp", "25", "--damping", "1.0",
    )  # fmt: skip
    log = recorded_log(raw)
    assert (log["vin"], log["kp"], log["damping"]) == (48.0, 25, 1.0)
    # Positions are recorded relative to the offset
    goals = np.array([e["goal_position"] for e in log["entries"]])
    positions = np.array([e["position"] for e in log["entries"]])
    assert np.mean(np.abs(goals - positions)) < 0.1
    assert servo.stopped
    check_pipeline(tmp_path, monkeypatch, raw, "erob80_50")


def unitree_fakes(monkeypatch, clock, servo):
    serial = fake_hardware.fake_serial(servo, rotor_zero=2.0, encoder_zero=1.0)
    monkeypatch.setitem(sys.modules, "serial", serial["serial"])
    # The J288 tools time their loop with time.perf_counter
    monkeypatch.setattr(time, "perf_counter", clock.time)


def test_unitree_j288_recorder(tmp_path, monkeypatch, clock, servo):
    from bam.unitree.digital_servo import sent_gains

    unitree_fakes(monkeypatch, clock, servo)
    # The hanging angle, as bam.unitree.calibrate stores it
    zero_file = tmp_path / "zero.json"
    json.dump({"method": "level", "output_encoder_zero": 1.0}, open(zero_file, "w"))
    raw = tmp_path / "raw"
    run_module(
        monkeypatch, "bam.unitree.record",
        "--port", "/dev/fake", "--zero-file", str(zero_file), "--mass", "0.4",
        "--arm-mass", "0.017", "--length", "0.15", "--mass-inertia", "1.5e-4",
        "--logdir", str(raw), "--profile", "sin_sin", "--kp", "2", "--kd", "0.05",
    )  # fmt: skip

    log = recorded_log(raw)
    assert servo.port == "/dev/fake" and not servo.torque
    assert log["motor"] == "unitree_j288" and log["aborted"] is None
    assert (log["mass"], log["length"], log["mass_inertia"]) == (0.4, 0.15, 1.5e-4)
    # The gains are logged as the servo receives them (kp 2 is sent as 31 counts)
    assert (log["kp"], log["kd"]) == sent_gains(2.0, 0.05) != (2.0, 0.05)
    assert log["vin"] == 25.0
    # The rotor position of the hanging arm, recovered from the output encoder
    assert log["zero_position"] == pytest.approx(2.0, abs=1e-3)
    check_entries(log, "sin_sin")
    # The commands and readings the J288 model replays and is scored against
    assert {"kp", "kd", "goal_speed", "goal_torque", "torque", "reported_speed"} <= (
        log["entries"][0].keys()
    )
    check_pipeline(tmp_path, monkeypatch, raw, "unitree_j288")


def test_unitree_j288_calibration(tmp_path, monkeypatch, clock, servo):
    unitree_fakes(monkeypatch, clock, servo)
    servo.TIME_CONSTANT = float("inf")  # a bare arm stays where it is put
    # Where the arm is put at each prompt: roughly down, then horizontal on
    # each side with a small error of the level
    placements = iter([0.2, np.pi / 2 + 0.004, -np.pi / 2 + 0.002])
    monkeypatch.setattr(
        "builtins.input", lambda prompt: setattr(servo, "position", next(placements))
    )
    zero_file = tmp_path / "zero.json"
    run_module(
        monkeypatch, "bam.unitree.calibrate", "--port", "/dev/fake",
        "--output", str(zero_file),
    )  # fmt: skip
    zero = json.load(open(zero_file))
    # The hanging angle is the mean of what the two sides give
    assert zero["output_encoder_zero"] == pytest.approx(1.003, abs=1e-3)
    assert zero["side_spread"] == pytest.approx(0.002, abs=1e-3)


@pytest.mark.parametrize(
    "module, args, expected",
    [
        (
            "bam.feetech.all_record",
            ["--mass", "0.2", "--length", "0.15", "--arm_mass", "0.01", "--motor",
             "sts3215", "--id", "2", "--logdir", "raw", "--vin", "12"],
            ["--mass 0.2 ", "--arm_mass 0.01", "--id 2", "--vin 12.0",
             "--port /dev/ttyACM0"],
        ),
        (
            "bam.dynamixel.all_record",
            ["--mass", "0.1", "--arm-mass", "0.01", "--length", "0.1", "--motor",
             "xl330", "--logdir", "raw", "--vin", "7.5"],
            ["--arm-mass 0.01", "--motor xl330", "--vin 7.5"],
        ),
        (
            "bam.dynamixel.all_record",
            ["--mass", "0.1", "--arm-mass", "0.01", "--length", "0.1", "--motor",
             "xl330i", "--logdir", "raw", "--vin", "5.2"],
            ["--motor xl330i", "--kp ", "--kd "],
        ),
        (
            "bam.erob.all_record",
            ["--offset", "0.3", "--damping", "1.0", "--mass", "5", "--arm_mass",
             "0.5", "--length", "0.5", "--motor", "erob80_50", "--logdir", "raw",
             "--vin", "48"],
            ["--offset 0.3", "--damping 1.0", "--vin 48.0"],
        ),
    ],
)  # fmt: skip
def test_all_record_commands(monkeypatch, clock, module, args, expected):
    import os

    commands = []
    monkeypatch.setattr(os, "system", lambda command: commands.append(command) or 0)
    run_module(monkeypatch, module, *args)
    assert commands
    for command in commands:
        for part in expected:
            assert part in command, (part, command)
        name = command.split("--trajectory ")[1].split()[0]
        assert name in trajectories
    # Every trajectory with every gain
    gains = {c.split("--kp ")[1].split()[0] for c in commands}
    names = {c.split("--trajectory ")[1].split()[0] for c in commands}
    assert len(commands) == len(gains) * len(names)
