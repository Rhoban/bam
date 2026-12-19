"""Unitree J288: firmware control law, speed filter, mode 0 braking, and the
replay of the commands of a log."""

import numpy as np
import pytest

from bam.actuators import actuators
from bam.model import models
from bam.unitree.actuator import J288Pendulum
from bam.unitree.digital_servo import KD_STEP, KP_STEP, SPEED_STEP, TORQUE_STEP


def make(model="m1", quantize=False, **params):
    m = models[model]()
    m.set_actuator(actuators["unitree_j288"]())
    m.actuator.quantize = quantize
    # Friction off unless a test asks for it, so torques are easy to predict.
    for name in ("friction_base", "friction_viscous", "friction_stribeck"):
        if hasattr(m, name):
            getattr(m, name).value = 0.0
    for name, value in params.items():
        getattr(m, name).value = value
    return m


def test_pd_law_and_quantization():
    m = make()
    act = m.actuator
    act.kp, act.kd, act.tau_ff, act.w_des = 0.5, 0.05, 0.02, 1.0
    # First call seeds the filter with dq, so w_filtered == dq.
    tau = act.compute_control(q_target=0.2, q=0.0, dq=0.4, dt=0.001)
    assert tau == pytest.approx(0.02 + 0.5 * 0.2 + 0.05 * (1.0 - 0.4))

    act.quantize = True
    act.reset()
    tau_q = act.compute_control(q_target=0.2, q=0.0, dq=0.4, dt=0.001)
    sent = lambda x, step: round(x / step) * step  # noqa: E731
    expected = (
        sent(0.02, TORQUE_STEP)
        + sent(0.5, KP_STEP) * 0.2
        + sent(0.05, KD_STEP) * (sent(1.0, SPEED_STEP) - 0.4)
    )
    assert tau_q == pytest.approx(expected, abs=1e-9)


def test_torque_limit():
    m = make(torque_limit=1.0)
    act = m.actuator
    act.kp, act.kd = 4.0, 0.0
    assert act.compute_control(1.0, 0.0, 0.0, 0.001) == pytest.approx(1.0)
    assert act.compute_control(-1.0, 0.0, 0.0, 0.001) == pytest.approx(-1.0)


def test_voltage_limit():
    m = make(torque_limit=1.0)
    act = m.actuator
    act.vin = 25.2
    kt, R, ke = m.kt.value, m.R.value, m.ke.value
    act.kp, act.kd = 50.0, 0.0
    # Driving forward at speed: capped by the voltage left after back-EMF.
    for dq in (20.0, 30.0, 34.0):
        act.reset()
        tau = act.compute_control(10.0, 0.0, dq, 0.001)
        assert tau == pytest.approx(min(1.0, kt / R * (25.2 - ke * dq)))
    # At the no-load speed nothing is left.
    act.reset()
    assert act.compute_control(10.0, 0.0, 25.2 / ke, 0.001) == pytest.approx(0.0)
    # Braking against the motion is not voltage limited at these speeds.
    act.reset()
    assert act.compute_control(-10.0, 0.0, 20.0, 0.001) == pytest.approx(-1.0)


def test_speed_filter_time_constant():
    m = make(speed_filter_tau=0.015)
    act = m.actuator
    act.kp, act.kd, act.w_des = 0.0, 1.0, 0.0
    act.compute_control(0.0, 0.0, 0.0, 0.0005)  # seed at rest
    dt, t = 0.0005, 0.0
    while t < 0.015 - 1e-9:
        tau = act.compute_control(0.0, 0.0, 1.0, dt)
        t += dt
    # After one time constant the filtered speed is at 1 - 1/e of the step.
    assert act.w_filtered == pytest.approx(1.0 - np.exp(-1.0), rel=1e-6)
    assert tau == pytest.approx(-act.w_filtered)


def test_mode0_braking_and_reported_torque():
    m = make()
    act = m.actuator
    act.quantize = True
    gain = act.braking_gain()
    assert gain == pytest.approx(m.kt.value * m.ke.value / m.R.value)
    assert act.compute_torque(0.3, False, 0.0, 2.0) == pytest.approx(-gain * 2.0)
    assert act.reported_torque == pytest.approx(
        round(-gain * 2.0 / TORQUE_STEP) * TORQUE_STEP
    )
    act.enabled = False
    assert act.compute_torque(0.3, True, 0.0, 2.0) == pytest.approx(-gain * 2.0)
    act.enabled = np.array([True, False])
    out = act.compute_torque(np.array([0.3, 0.3]), True, 0.0, np.array([2.0, 2.0]))
    assert out == pytest.approx([0.3, -gain * 2.0])


def test_state_and_deferred_reset():
    m = make()
    act = m.actuator
    act.kp, act.kd = 0.0, 1.0
    act.compute_control(np.zeros(3), np.zeros(3), np.zeros(3), 0.001)
    for _ in range(50):
        act.compute_control(np.zeros(3), np.zeros(3), np.ones(3), 0.001)
    saved = act.get_state()
    assert np.all(act.w_filtered > 0.9)

    # Reset only env 1: re-seeded from the next velocity it is given.
    act.reset(np.array([1]))
    act.compute_control(np.zeros(3), np.zeros(3), np.full(3, 5.0), 0.0)
    assert act.w_filtered[1] == pytest.approx(5.0)
    assert act.w_filtered[0] < 1.0

    # State swap isolates independent simulations sharing the model.
    act.set_state(saved)
    assert np.all(act.w_filtered == saved[0])


def _log(entries, dt=0.001, **meta):
    log = {
        "mass": 0.1,
        "arm_mass": 0.0,
        "length": 0.1,
        "kp": 0.0,
        "vin": 25.2,
        "dt": dt,
    }
    log.update(meta)
    log["entries"] = entries
    return log


def test_log_replay_and_delay():
    m = make()
    act = m.actuator
    torques = [0.0, 0.1, 0.2, 0.3, 0.4]
    entries = [{"goal_position": 0.0, "goal_torque": t, "kd": 0.0} for t in torques]

    act.load_log(_log(entries))
    out = [act.compute_control(0.0, 0.0, 0.0, 0.001) for _ in torques]
    assert out == pytest.approx(torques)

    # A delay of one step shifts the replayed commands like the goal position.
    m.command_delay.value = 0.001
    act.load_log(_log(entries))
    out = [act.compute_control(0.0, 0.0, 0.0, 0.001) for _ in torques]
    assert out == pytest.approx([0.0, 0.0, 0.1, 0.2, 0.3])

    # A reset (the simulator's reset_period) does not rewind the replay.
    m.command_delay.value = 0.0
    act.load_log(_log(entries))
    act.compute_control(0.0, 0.0, 0.0, 0.001)
    act.reset()
    assert act.compute_control(0.0, 0.0, 0.0, 0.001) == pytest.approx(0.1)


def test_pendulum_mass_inertia():
    bench = J288Pendulum(
        {"mass": 0.6, "arm_mass": 0.03, "length": 0.075, "mass_inertia": 1.2e-4}
    )
    plain = J288Pendulum({"mass": 0.6, "arm_mass": 0.03, "length": 0.075})
    assert bench.compute_mass(0, 0) - plain.compute_mass(0, 0) == pytest.approx(1.2e-4)
    assert bench.compute_bias(0.5, 0) == plain.compute_bias(0.5, 0)
