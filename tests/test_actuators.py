"""Actuator control laws and torque equations (bam.actuator and subclasses)."""

import numpy as np
import pytest

from bam.actuator import NumpyBackend, TorchBackend
from bam.actuators import actuators
from bam.model import models

from conftest import make_log


def make(actuator: str, model: str = "m1"):
    m = models[model]()
    m.set_actuator(actuators[actuator]())
    m.actuator.load_log(make_log("sin_sin", 0.1, 0.1, 0.01, 0.1, kp=16.0))
    return m


@pytest.mark.parametrize("actuator", sorted(actuators))
def test_actuator_initializes_model(actuator):
    model = make(actuator)
    parameters = model.get_parameters()
    assert "armature" in parameters
    assert model.actuator.get_extra_inertia() > 0
    assert isinstance(model.actuator.control_unit(), str)


@pytest.mark.parametrize("actuator", sorted(actuators))
def test_control_and_torque_vectorize(actuator):
    # Arrays (batched logs in bam.fit) give the same values as scalars
    rng = np.random.default_rng(0)
    q_target, q, dq = rng.normal(size=(3, 20))
    model = make(actuator)
    act = model.actuator

    model.reset()
    control = act.compute_control(q_target, q, dq, 0.005)
    torque = act.compute_torque(control, True, q, dq)

    for i in range(len(q)):
        model.reset()
        c = act.compute_control(q_target[i], q[i], dq[i], 0.005)
        t = act.compute_torque(c, True, q[i], dq[i])
        np.testing.assert_allclose(control[i], c, rtol=1e-12, atol=1e-12)
        np.testing.assert_allclose(torque[i], t, rtol=1e-12, atol=1e-12)


@pytest.mark.parametrize("actuator", sorted(actuators))
def test_torque_disabled(actuator):
    model = make(actuator)
    act = model.actuator
    control = act.compute_control(1.0, 0.0, 0.0, 0.005)
    assert act.compute_torque(control, False, 0.0, 0.0) == 0.0


@pytest.mark.parametrize("actuator", sorted(actuators))
def test_torch_backend_matches_numpy(actuator):
    # The mjlab backend evaluates the same control law on torch tensors
    torch = pytest.importorskip("torch")
    rng = np.random.default_rng(1)
    q_target, q, dq = rng.normal(size=(3, 8, 2))

    model = make(actuator)
    act = model.actuator
    act.backend = NumpyBackend()
    model.reset()
    control = act.compute_control(q_target, q, dq, 0.005)
    torque = act.compute_torque(control, True, q, dq)

    act.backend = TorchBackend()
    model.reset()
    t = lambda x: torch.as_tensor(x, dtype=torch.float64)  # noqa: E731
    control_t = act.compute_control(t(q_target), t(q), t(dq), 0.005)
    torque_t = act.compute_torque(control_t, True, t(q), t(dq))

    np.testing.assert_allclose(np.asarray(control_t), control, rtol=1e-12, atol=1e-12)
    np.testing.assert_allclose(np.asarray(torque_t), torque, rtol=1e-12, atol=1e-12)


def test_voltage_controlled_saturates_at_max_pwm():
    model = make("mx64")
    act = model.actuator
    volts = act.compute_control(10.0, 0.0, 0.0, 0.005)
    assert volts == pytest.approx(act.vin * act.max_pwm)


def test_voltage_controlled_back_emf():
    model = make("mx64")
    act = model.actuator
    kt, R = model.kt.value, model.R.value
    assert act.compute_torque(0.0, True, 0.0, 2.0) == pytest.approx(-(kt**2) * 2.0 / R)


def test_current_limiter():
    # With max_current, the current stays within the limit when the voltage allows
    model = make("mx64")
    act = model.actuator
    act.max_current = 0.5
    kt, R = model.kt.value, model.R.value
    volts = act.compute_control(10.0, 0.0, 0.0, 0.005)
    assert volts / R == pytest.approx(0.5)
    assert act.compute_torque(volts, True, 0.0, 0.0) == pytest.approx(kt * 0.5)


def test_load_log_sets_firmware_settings():
    model = make("mx64")
    model.actuator.load_log(make_log("sin_sin", 0.1, 0.1, 0.0, 0.1, kp=12.0, vin=11.0))
    assert model.actuator.kp == 12.0
    assert model.actuator.vin == 11.0


def test_to_mujoco_includes_the_identified_gain_ratio():
    from bam.model import load_model
    from bam.to_mujoco import to_mujoco

    model = load_model(motor_name="waveshare_st3025", model="m1")
    act = model.actuator
    act.load_log(make_log("sin_sin", 0.1, 0.1, 0.0, 0.1, kp=16.0, vin=12.0))
    expected = (
        act.error_gain
        * model.error_gain_ratio.value
        * 16.0
        * 12.0
        * act.max_pwm
        * model.kt.value
        / model.R.value
    )
    assert model.error_gain_ratio.value != 1.0
    assert to_mujoco(act)["kp"] == pytest.approx(expected)
