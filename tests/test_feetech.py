"""Feetech STS3215: stateful firmware target and acceleration profile."""

import numpy as np
import pytest

from bam.feetech.actuator import STS3215Actuator
from bam.model import load_model

from conftest import make_log

UNIT = STS3215Actuator.ACCELERATION_UNIT


def model():
    return load_model(motor_name="feetech_sts3215_12V", model="m6")


@pytest.mark.parametrize(
    "registers, units",
    [
        ((0, 0, 1), 0),  # disabled
        ((0, 50, 1), 50),  # factory values
        ((254, 254, 1), 254),  # LeRobot
        ((100, 50, 1), 50),  # register 41 capped by register 85
        ((25, 0, 1), 25),  # no cap
        ((0, 50, 2), 100),  # multiplier
    ],
)
def test_register_acceleration(registers, units):
    assert STS3215Actuator.register_acceleration(*registers) == pytest.approx(
        units * UNIT
    )


def test_register_acceleration_vectorizes():
    values = STS3215Actuator.register_acceleration([0, 254], [50, 254])
    np.testing.assert_allclose(values, [50 * UNIT, 254 * UNIT])


def test_internal_target_is_rate_limited():
    m = model()
    act = m.actuator
    dt = 0.005
    act.compute_control(1.0, 0.0, 0.0, dt)
    step = m.max_velocity.value * dt
    assert act.q_target_smooth == pytest.approx(step)


def test_reset_reseeds_internal_target():
    m = model()
    act = m.actuator
    act.compute_control(1.0, 0.0, 0.0, 0.005)
    m.reset()
    assert act.q_target_smooth is None
    act.compute_control(0.3, 0.3, 0.0, 0.005)
    assert act.q_target_smooth == pytest.approx(0.3)


def test_partial_reset_of_a_batch():
    m = model()
    act = m.actuator
    q = np.zeros(3)
    act.compute_control(np.ones(3), q, q, 0.005)
    before = act.q_target_smooth.copy()
    m.reset(np.array([1]))
    act.compute_control(np.ones(3), np.array([0.0, 0.7, 0.0]), q, 0.0)
    assert act.q_target_smooth[0] == pytest.approx(before[0])
    assert act.q_target_smooth[1] == pytest.approx(0.7)


def test_state_round_trip():
    m = model()
    act = m.actuator
    act.compute_control(1.0, 0.0, 0.0, 0.005)
    state = act.get_state()
    a = act.compute_control(1.0, 0.0, 0.0, 0.005)
    act.set_state(state)
    b = act.compute_control(1.0, 0.0, 0.0, 0.005)
    assert a == b


def test_profile_is_off_by_default():
    m = model()
    m.actuator.load_log(make_log("steps", 0.1, 0.2, 0.0, 0.1, kp=8.0))
    assert m.actuator.profile_acceleration is None


def test_profile_read_from_log():
    m = model()
    log = make_log("steps", 0.1, 0.2, 0.0, 0.1, kp=8.0)
    log["acceleration"] = 254
    log["maximum_acceleration"] = 254
    m.actuator.load_log(log)
    assert m.actuator.profile_acceleration == pytest.approx(254 * UNIT)


def test_profile_limits_acceleration():
    # With the profile, the internal target accelerates at most at the profile
    # acceleration, and stops on the goal
    m = model()
    act = m.actuator
    act.profile_acceleration = 20.0
    dt = 0.005
    targets = []
    for _ in range(400):
        act.compute_control(1.0, 0.0, 0.0, dt)
        targets.append(float(act.q_target_smooth))
    velocity = np.diff([0.0] + targets) / dt
    acceleration = np.diff([0.0] + list(velocity)) / dt
    assert np.max(np.abs(acceleration)) <= 20.0 + 1e-6
    assert targets[-1] == pytest.approx(1.0, abs=1e-9)
