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


def test_profile_batch_matches_single():
    # A batch with different profiles, one of them disabled (0), gives the same
    # internal targets as each entry evaluated on its own
    accelerations = np.array([0.0, 10.0, 40.0])
    goals = np.array([1.0, -0.5, 0.8])
    dt = 0.005

    m = model()
    m.actuator.profile_acceleration = accelerations
    q = np.zeros(3)
    batch = []
    for _ in range(100):
        m.actuator.compute_control(goals, q, q, dt)
        batch.append(np.array(m.actuator.q_target_smooth))

    for i in range(3):
        single = model()
        single.actuator.profile_acceleration = (
            None if accelerations[i] == 0 else accelerations[i]
        )
        for k in range(100):
            single.actuator.compute_control(goals[i], 0.0, 0.0, dt)
            assert single.actuator.q_target_smooth == pytest.approx(batch[k][i])


def test_profile_with_torch():
    torch = pytest.importorskip("torch")
    from bam.actuator import TorchBackend

    m = model()
    m.actuator.profile_acceleration = 20.0
    numpy_targets = []
    for _ in range(50):
        m.actuator.compute_control(1.0, 0.0, 0.0, 0.005)
        numpy_targets.append(float(m.actuator.q_target_smooth))

    m = model()
    m.actuator.backend = TorchBackend()
    m.actuator.profile_acceleration = 20.0
    zero = torch.zeros(2, 1, dtype=torch.float64)
    for k in range(50):
        m.actuator.compute_control(zero + 1.0, zero, zero, 0.005)
        assert m.actuator.q_target_smooth[0, 0].item() == pytest.approx(
            numpy_targets[k]
        )


def test_partial_reset_with_the_profile():
    m = model()
    act = m.actuator
    act.profile_acceleration = 20.0
    q = np.zeros(2)
    for _ in range(50):
        act.compute_control(np.ones(2), q, q, 0.005)
    moving = act.dq_target_smooth.copy()
    assert np.all(moving > 0)
    # The same, without reset
    other = model()
    other.actuator.profile_acceleration = 20.0
    for _ in range(51):
        other.actuator.compute_control(np.ones(2), q, q, 0.005)

    m.reset(np.array([1]))
    act.compute_control(np.ones(2), np.array([0.0, 0.4]), q, 0.005)
    # env 1 restarts at rest from its new position, env 0 is not affected
    assert act.dq_target_smooth[1] == pytest.approx(20.0 * 0.005)
    assert act.q_target_smooth[1] == pytest.approx(0.4 + 20.0 * 0.005**2)
    assert act.q_target_smooth[0] == other.actuator.q_target_smooth[0]
    assert act.dq_target_smooth[0] == other.actuator.dq_target_smooth[0]
