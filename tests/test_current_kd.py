"""Firmware D gain of current-controlled actuators, tested on the XL330 in
current-based position mode.

The D term uses the rate of change of the position error. The actuator has to
remember the previous goal to compute it.
"""

import numpy as np
import pytest

from bam.actuator import TorchBackend
from bam.actuators import actuators
from bam.model import load_model_from_dict, models

from conftest import PARAMS_ROOT, make_log

DT = 0.005


def make(kp=0.0, kd=800.0):
    model = models["m1"]()
    model.set_actuator(actuators["xl330i"]())
    act = model.actuator
    act.vin = 1000.0  # high enough to never limit the current
    act.kp, act.kd = kp, kd
    return model


def xl330i_params():
    """The published XL330 parameters, for current-based position mode."""
    import json

    return {**json.load(open(PARAMS_ROOT / "xl330/m6.json")), "actuator": "xl330i"}


def test_velocity_error_gain():
    # The firmware outputs D / 16 mA for each encoder count by which the error
    # changes in 1 ms
    counts_per_rad = 4096 / (2 * np.pi)
    act = make().actuator
    assert act.velocity_error_gain == pytest.approx(counts_per_rad / 16 / 1000 / 1000)


def test_kd_is_zero_by_default():
    act = make().actuator
    assert actuators["xl330i"]().kd == 0.0
    act.load_log(make_log("sin_sin", 0.1, 0.1, 0.0, 0.1, kp=200.0))
    assert act.kd == 0.0
    act.load_log(make_log("sin_sin", 0.1, 0.1, 0.0, 0.1, kp=200.0, kd=330.0))
    assert act.kd == 330.0


def test_without_kd_the_goal_motion_does_not_matter():
    model = make(kp=100.0, kd=0.0)
    act = model.actuator
    act.compute_control(-1.0, 0.0, 0.0, DT)
    moving = act.compute_control(0.5, 0.1, 2.0, DT)
    assert moving == pytest.approx(0.4 * 100.0 * act.error_gain, rel=1e-12)


def test_kd_acts_on_the_joint_velocity():
    act = make().actuator
    act.compute_control(0.3, 0.3, 0.0, DT)
    current = act.compute_control(0.3, 0.3, 2.0, DT)
    assert current == pytest.approx(-800 * act.velocity_error_gain * 2.0)


@pytest.mark.parametrize("dt", [0.0005, 0.001, 0.002, 0.005])
def test_kd_acts_on_the_goal_velocity(dt):
    # The goal moves at a constant speed. The D term is zero if the joint moves at
    # the same speed, and proportional to the goal's speed if the joint is at rest.
    # Neither depends on the timestep.
    act = make().actuator
    speed = 2.0
    act.compute_control(0.0, 0.0, speed, dt)
    assert act.compute_control(speed * dt, 0.0, speed, dt) == pytest.approx(0, abs=1e-12)
    at_rest = act.compute_control(2 * speed * dt, 0.0, 0.0, dt)
    assert at_rest == pytest.approx(800 * act.velocity_error_gain * speed)


@pytest.mark.parametrize("dt", [0.001, 0.002, 0.005])
def test_goal_jump_lasts_one_firmware_tick(dt):
    # The firmware outputs the current limit for 1 ms, then nothing. The simulated
    # current, averaged over the timestep, must add up to the same total.
    model = make()
    act = model.actuator
    act.compute_control(0.0, 0.0, 0.0, dt)
    total = act.compute_control(0.5, 0.0, 0.0, dt) * dt
    assert total == pytest.approx(model.current_limit.value * 0.001)
    assert act.compute_control(0.5, 0.0, 0.0, dt) == 0.0


def test_first_goal_is_not_a_jump():
    act = make().actuator
    assert act.compute_control(0.5, 0.0, 0.0, DT) == 0.0


def test_current_limit_applies_to_the_sum():
    model = make(kp=400.0)
    act = model.actuator
    limit = model.current_limit.value
    assert act.compute_control(1000.0, 0.0, -50.0, DT) == pytest.approx(limit)
    # The P term alone exceeds the limit, and the D term cancels it exactly: the
    # result is 0 only if the limit is applied after adding them
    speed = 10.0 * 400.0 * act.error_gain / (800.0 * act.velocity_error_gain)
    assert act.compute_control(1000.0, 990.0, speed, DT) == pytest.approx(0, abs=1e-9)


def test_goal_updated_in_place():
    # The simulators write new goals into the same array, so the actuator must keep
    # a copy of the previous goal, not a reference to it
    act = make().actuator
    goal, zero = np.zeros(2), np.zeros(2)
    act.compute_control(goal, zero, zero, DT)
    goal[1] = 0.01
    current = act.compute_control(goal, zero, zero, DT)
    assert current[0] == 0.0
    assert current[1] == pytest.approx(800 * act.velocity_error_gain * 0.01 / DT)


def test_goal_motion_without_elapsed_time_is_kept():
    # MujocoController uses dt = 0 on its first update. A goal change at that point
    # must count in the next timestep.
    act = make().actuator
    act.compute_control(0.0, 0.0, 0.0, DT)
    assert act.compute_control(0.01, 0.0, 0.0, 0.0) == 0.0
    assert act.compute_control(0.01, 0.0, 0.0, DT) > 0.0


def test_state_round_trip():
    act = make().actuator
    act.compute_control(0.0, 0.0, 0.0, DT)
    state = act.get_state()
    first = act.compute_control(0.01, 0.0, 0.0, DT)
    assert act.compute_control(0.01, 0.0, 0.0, DT) == 0.0
    act.set_state(state)
    assert act.compute_control(0.01, 0.0, 0.0, DT) == first > 0.0


def test_reset():
    model = make()
    act = model.actuator
    zero = np.zeros(3)
    act.compute_control(zero, zero, zero, DT)
    model.reset(np.array([1]))
    current = act.compute_control(zero + 0.01, zero, zero, DT)
    assert current[1] == 0.0 and np.all(current[[0, 2]] > 0.0)
    model.reset()
    assert np.all(act.compute_control(zero, zero, zero, DT) == 0.0)


def test_batch_and_torch_match_scalars():
    torch = pytest.importorskip("torch")
    rng = np.random.default_rng(0)
    goals, qs, dqs = rng.normal(scale=0.2, size=(3, 20, 6))
    kps, kds = rng.uniform(100, 800, size=(2, 6))

    def rollout(kp, kd, columns, convert=lambda x: x, backend=None):
        act = make(kp, kd).actuator
        act.backend = backend or act.backend
        return [
            act.compute_control(*(convert(x[k][columns]) for x in (goals, qs, dqs)), DT)
            for k in range(len(goals))
        ]

    def tensor(x):
        return torch.as_tensor(x, dtype=torch.float64)

    batch = np.array(rollout(kps, kds, slice(None)))
    torched = rollout(tensor(kps), tensor(kds), slice(None), tensor, TorchBackend())
    np.testing.assert_allclose(torch.stack(torched).numpy(), batch, rtol=1e-12)
    for i in range(6):
        np.testing.assert_allclose(rollout(kps[i], kds[i], i), batch[:, i], rtol=1e-12)


def step_overshoot(dt, kd):
    """Overshoot of a 60 deg step with a light arm and no mass, as a fraction of
    the step."""
    from bam.simulate import Simulator

    model = load_model_from_dict(xl330i_params())
    log = make_log("sin_sin", 1.0, 0.0, 0.0065, 0.2, kp=400.0, kd=kd, vin=5.2, dt=dt)
    step = np.pi / 3
    for k, entry in enumerate(log["entries"]):
        entry.update(position=0.0, goal_position=step if k * dt >= 0.1 else 0.0)
    positions, _, _ = Simulator(model).rollout_log(log, simulate_control=True)
    return max(positions) / step - 1


def test_kd_removes_the_overshoot():
    assert step_overshoot(0.001, 0.0) > 0.1
    for dt in (0.001, 0.005):
        assert step_overshoot(dt, 570.0) < 0.01


def test_to_mujoco_folds_kd_into_damping():
    from bam.to_mujoco import to_mujoco

    model = make(kp=400.0, kd=0.0)
    act = model.actuator
    without = to_mujoco(act)["damping"]
    act.kd = 570.0
    added = to_mujoco(act)["damping"] - without
    assert added == pytest.approx(570 * act.velocity_error_gain * model.kt.value)


def test_mujoco_simulator_matches_reference():
    pytest.importorskip("mujoco")
    from bam import mujoco, simulate

    args = ("sin_time_square", 3.0, 0.1, 0.01, 0.1)
    log = make_log(*args, kp=200.0, kd=520.0, vin=5.2, dt=0.002)
    reference, _, _ = simulate.Simulator(
        load_model_from_dict(xl330i_params())
    ).rollout_log(log, simulate_control=True)
    positions, _, _ = mujoco.Simulator(
        load_model_from_dict(xl330i_params()), command_delay=True
    ).rollout_log(log)
    gap = np.abs(np.array(positions).reshape(-1) - np.array(reference).reshape(-1))
    assert gap.mean() < 0.003


def test_load_config_kd(tmp_path):
    pytest.importorskip("mujoco")
    import json

    from bam.mujoco import load_config
    from test_controllers import two_joints

    def load(params, **kwargs):
        config = {"arm": {"dofs": ["j1"], "model": params}}
        path = tmp_path / "config.json"
        json.dump(config, open(path, "w"))
        controllers, _ = load_config(str(path), *two_joints(), kp=400.0, vin=5.0, **kwargs)
        return controllers["arm"].model.actuator

    assert load(xl330i_params()).kd == 0.0
    assert load(xl330i_params(), kd=570.0).kd == 570.0
    with pytest.raises(NotImplementedError):
        load(json.load(open(PARAMS_ROOT / "mx64/m1.json")), kd=8.0)
