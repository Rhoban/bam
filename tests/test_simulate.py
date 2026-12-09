"""Reference simulator, testbench, trajectories and logs."""

import json

import numpy as np
import pytest

from bam import simulate
from bam.logs import Logs
from bam.model import load_model
from bam.testbench import Pendulum
from bam.trajectory import trajectories

from conftest import MOTORS, make_log, motor_log, motor_model


def test_fractional_delay_shift():
    goal = np.arange(10.0)
    np.testing.assert_allclose(simulate.fractional_delay_shift(goal, 0.0, 0.1), goal)
    shifted = simulate.fractional_delay_shift(goal, 0.25, 0.1)
    # 2.5 steps late, held at the first sample at the start
    np.testing.assert_allclose(shifted[:4], [0.0, 0.0, 0.0, 0.5])
    np.testing.assert_allclose(shifted[5:], goal[5:] - 2.5)


def test_fractional_delay_shift_batched():
    goal = np.stack([np.arange(10.0), 2 * np.arange(10.0)], axis=1)
    shifted = simulate.fractional_delay_shift(goal, 0.1, 0.1)
    np.testing.assert_allclose(shifted[1:, 0], goal[:-1, 0])
    np.testing.assert_allclose(shifted[1:, 1], goal[:-1, 1])


def test_pendulum():
    pendulum = Pendulum({"mass": 0.2, "arm_mass": 0.06, "length": 0.1})
    assert pendulum.compute_mass(0.3, 0.0) == pytest.approx(0.2 * 0.01 + 0.02 * 0.01)
    assert pendulum.compute_bias(np.pi / 2, 0.0) == pytest.approx(
        -(0.2 + 0.03) * 9.80665 * 0.1
    )
    assert pendulum.compute_bias(0.0, 0.0) == 0.0


@pytest.mark.parametrize("name", sorted(trajectories))
def test_trajectory_is_defined_over_its_duration(name):
    trajectory = trajectories[name]
    for t in np.arange(0.0, trajectory.duration, 0.005):
        angle, enable = trajectory(t)
        assert np.isfinite(angle)
        assert isinstance(bool(enable), bool)


@pytest.mark.parametrize("motor", MOTORS)
def test_holding_still_at_the_bottom(motor):
    # A pendulum at rest at the bottom with its goal there stays there
    model = motor_model(motor)
    log = motor_log(motor, "nothing", 1.0)
    for entry in log["entries"]:
        entry["torque_enable"] = True
    positions, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    assert np.max(np.abs(positions)) < 1e-6


@pytest.mark.parametrize("motor", MOTORS)
def test_tracks_a_slow_goal(motor):
    # The firmware loops are proportional: gravity leaves a static error, which
    # shrinks when the gain grows
    def tracking(kp_factor):
        model = motor_model(motor)
        log = motor_log(motor, "up_and_down", 3.0)
        log["kp"] = model.actuator.kp * kp_factor
        positions, _, _ = simulate.Simulator(model).rollout_log(
            log, simulate_control=True
        )
        goals = np.array([e["goal_position"] for e in log["entries"]])
        return np.array(positions), goals

    positions, goals = tracking(1.0)
    # At the top (3 s, goal pi/2), the arm went most of the way, without a large
    # overshoot
    assert 0.5 * goals[-1] < positions[-1] < goals[-1] + 0.05
    error = np.mean(np.abs(positions - goals))
    stiffer, _ = tracking(2.0)
    assert np.mean(np.abs(stiffer - goals)) < error


@pytest.mark.parametrize("motor", MOTORS)
def test_falls_when_torque_is_off(motor):
    model = motor_model(motor, "m1")
    log = motor_log(motor, "nothing", 1.0)
    log["entries"][0]["position"] = 1.0
    positions, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    assert positions[-1] < 0.9


@pytest.mark.parametrize("motor", MOTORS)
def test_reset_period_resynchronizes(motor):
    model = motor_model(motor)
    log = motor_log(motor, "sin_time_square", 2.0)
    positions, _, _ = simulate.Simulator(model).rollout_log(
        log, reset_period=0.1, simulate_control=True
    )
    assert len(positions) == len(log["entries"])
    # Re-synced to the recorded positions (the goal here), the error stays small
    goals = [e["goal_position"] for e in log["entries"]]
    assert np.mean(np.abs(np.array(positions) - goals)) < 0.1


@pytest.mark.parametrize("motor", MOTORS)
def test_batched_rollout_matches_single(motor):
    # bam.fit rolls out every log at once, as arrays
    model = motor_model(motor)
    mass = motor_log(motor, "sin_sin", 0.1)["mass"]
    logs = [
        motor_log(motor, "sin_sin", 1.0, mass=m, kp=k)
        for m, k in [(mass, model.actuator.kp), (2 * mass, 2 * model.actuator.kp)]
    ]
    single = [
        simulate.Simulator(model).rollout_log(log, simulate_control=True)[0]
        for log in logs
    ]

    batch = {k: np.array([log[k] for log in logs]) for k in logs[0] if k != "entries"}
    batch["dt"] = logs[0]["dt"]
    batch["entries"] = [
        {k: np.array([log["entries"][i][k] for log in logs]) for k in logs[0]["entries"][0]}
        for i in range(len(logs[0]["entries"]))
    ]
    positions, _, _ = simulate.Simulator(model).rollout_log(batch, simulate_control=True)
    positions = np.array(positions)
    for i in range(len(logs)):
        np.testing.assert_allclose(positions[:, i], single[i], rtol=0, atol=1e-12)


def test_logs_split_and_batch(tmp_path):
    for i, kp in enumerate([8, 16, 16, 32]):
        log = make_log("sin_sin", 0.5, 0.1, 0.01, 0.1, kp=kp)
        json.dump(log, open(tmp_path / f"{i}.json", "w"))
    logs = Logs(str(tmp_path))
    validation = logs.split(16)
    assert sorted(log["kp"] for log in logs.logs) == [8, 32]
    assert [log["kp"] for log in validation.logs] == [16, 16]
    batch = logs.make_batch()
    assert batch["mass"].shape == (2,)
    assert batch["entries"][0]["position"].shape == (2,)


def test_logs_default_arm_mass(tmp_path):
    log = make_log("sin_sin", 0.5, 0.1, 0.01, 0.1, kp=8)
    del log["arm_mass"]
    json.dump(log, open(tmp_path / "a.json", "w"))
    log["arm-mass"] = 0.02
    json.dump(log, open(tmp_path / "b.json", "w"))
    masses = sorted(log["arm_mass"] for log in Logs(str(tmp_path)).logs)
    assert masses == [0.0, 0.02]


def test_trajectories_hold_after_their_duration():
    for name, trajectory in trajectories.items():
        angle, _ = trajectory(trajectory.duration + 1.0)
        assert np.isfinite(angle), name


def test_recording_scripts_use_known_trajectories():
    # The all_record scripts loop over trajectory names, which must exist
    import ast
    from pathlib import Path

    import bam

    for script in Path(bam.__file__).parent.glob("*/all_record.py"):
        tree = ast.parse(script.read_text())
        for node in tree.body:
            if (
                isinstance(node, ast.Assign)
                and getattr(node.targets[0], "id", None) == "trajectories"
            ):
                names = ast.literal_eval(node.value)
                unknown = set(names) - set(trajectories)
                assert not unknown, f"{script}: {unknown}"


def test_message_die_exits_with_an_error(capsys):
    from bam import message

    with pytest.raises(SystemExit) as exit_info:
        message.die("something went wrong")
    assert exit_info.value.code == 1
    out = capsys.readouterr().out
    assert "something went wrong" in out and "None" not in out


def test_cubic_interpolation():
    from bam.trajectory import cubic_interpolate

    keyframes = [[0.0, 0.0, 0.0], [2.0, 1.0, 0.0], [3.0, 0.5, -1.0]]
    for t, x, _ in keyframes:
        assert cubic_interpolate(keyframes, t) == pytest.approx(x)
    # Derivatives at the keyframes, by finite differences
    eps = 1e-6
    for t, _, dx in keyframes[1:-1]:
        slope = (
            cubic_interpolate(keyframes, t + eps) - cubic_interpolate(keyframes, t - eps)
        ) / (2 * eps)
        assert slope == pytest.approx(dx, abs=1e-4)
    # Held outside of the keyframes
    assert cubic_interpolate(keyframes, -1.0) == 0.0
    assert cubic_interpolate(keyframes, 10.0) == 0.5


@pytest.mark.parametrize("motor", MOTORS)
def test_command_delay_shifts_the_response(motor):
    # With a command delay, the simulated response is the one without delay,
    # shifted in time
    model = motor_model(motor, "m1")
    log = motor_log(motor, "sin_time_square", 2.0)
    model.command_delay.value = 0.0
    base, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    model.command_delay.value = 0.05  # 10 steps
    delayed, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    np.testing.assert_allclose(delayed[10:], base[:-10], atol=1e-9)


@pytest.mark.parametrize("motor", MOTORS)
def test_rollout_with_the_recorded_control(motor):
    # With simulate_control=False, the recorded control signal is replayed
    model = motor_model(motor, "m1")
    log = motor_log(motor, "sin_sin", 1.0)
    simulated, _, controls = simulate.Simulator(model).rollout_log(
        log, simulate_control=True
    )
    for entry, control in zip(log["entries"], controls):
        entry["control"] = float(control)
    replayed, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=False)
    np.testing.assert_allclose(replayed, simulated, atol=1e-12)
