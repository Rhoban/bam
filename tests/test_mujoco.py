"""MuJoCo (CPU) backend: it must reproduce the reference simulator."""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from bam import mujoco as bam_mujoco  # noqa: E402
from bam.model import load_model  # noqa: E402
from bam.testbench import Pendulum  # noqa: E402
from bam.testbench_mujoco import Pendulum as MujocoPendulum  # noqa: E402

from conftest import BUNDLED_PARAMS, PARAMS_ROOT, golden_logs  # noqa: E402
from make_golden import rollout  # noqa: E402

#: Mean position difference allowed with the reference simulator [rad]. The
#: free fall of lift_and_drop amplifies small differences in the solvers.
TOLERANCE = {"lift_and_drop": 0.010}
DEFAULT_TOLERANCE = 0.002

# eRob actuators are not offered in MuJoCo (they have no supply voltage)
MUJOCO_PARAMS = [p for p in BUNDLED_PARAMS if not p.startswith("erob")]


@pytest.mark.parametrize("params", MUJOCO_PARAMS)
def test_mujoco_matches_reference(params):
    for trajectory, log in golden_logs(params).items():
        reference = rollout(params, log)
        model = load_model(str(PARAMS_ROOT / params))
        simulator = bam_mujoco.Simulator(model, command_delay=True)
        positions, _, _ = simulator.rollout_log(log)
        positions = np.array([float(np.asarray(p).ravel()[0]) for p in positions])
        gap = np.mean(np.abs(positions - reference))
        tolerance = TOLERANCE.get(trajectory, DEFAULT_TOLERANCE)
        assert gap < tolerance, f"{trajectory}: {gap * 1000:.2f} mrad"


@pytest.mark.parametrize(
    "mass, arm_mass, length", [(0.2, 0.05, 0.1), (0.5, 0.0, 0.2), (0.0, 0.1, 0.15)]
)
def test_pendulum_spec_matches_analytic(mass, arm_mass, length):
    log = {"mass": mass, "arm_mass": arm_mass, "length": length}
    analytic = Pendulum(log)
    model = MujocoPendulum(log).build_spec().compile()
    data = mujoco.MjData(model)
    q = 0.7
    data.qpos[0] = q
    mujoco.mj_forward(model, data)

    # Inertia about the pivot and gravity torque
    inertia = np.zeros(model.nv)
    mujoco.mj_mulM(model, data, inertia, np.ones(model.nv))
    assert inertia[0] == pytest.approx(analytic.compute_mass(q, 0.0), rel=1e-6)
    assert -data.qfrc_bias[0] == pytest.approx(analytic.compute_bias(q, 0.0), rel=1e-6)


def test_controller_on_a_custom_model():
    # MujocoController drives a joint of a user model, as documented
    model = load_model(motor_name="xl330", model="m6")
    model.actuator.kp = 400.0
    spec = MujocoPendulum({"mass": 0.1, "arm_mass": 0.01, "length": 0.1}).build_spec(
        "joint"
    )
    mj_model = spec.compile()
    mj_data = mujoco.MjData(mj_model)
    controller = bam_mujoco.MujocoController(model, "joint", mj_model, mj_data)
    controller.set_q_target("joint", 0.5)
    for _ in range(400):
        controller.update()
        mujoco.mj_step(mj_model, mj_data)
    assert mj_data.qpos[0] == pytest.approx(0.5, abs=0.05)


class BrakingActuator(type(load_model(motor_name="mx64", model="m1").actuator)):
    """An MX actuator whose H-bridge brakes the motor when torque is off, as the
    Unitree J288 and MangDang MD-300 firmwares do."""

    def compute_torque(self, control, torque_enable, q, dq):
        powered = super().compute_torque(control, True, q, dq)
        braking = -(self.model.kt.value**2) * dq / self.model.R.value
        return powered * torque_enable + braking * (1 - torque_enable)


@pytest.mark.xfail(
    strict=True,
    reason="MuJoCo zeroes the torque when torque is off instead of calling "
    "compute_torque, so actuators that brake fall freely",
)
def test_mujoco_lets_the_actuator_handle_torque_off():
    from bam import simulate
    from bam.model import models
    from bam.testbench import Pendulum as AnalyticPendulum

    def braking_model():
        model = models["m1"]()
        model.set_actuator(BrakingActuator(AnalyticPendulum))
        model.load_parameters_from_dict(
            {"kt": 1.6, "R": 2.0, "armature": 0.005, "friction_base": 0.01}
        )
        return model

    log = golden_logs("mx64/m1.json")["lift_and_drop"]
    model = braking_model()
    reference, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    positions, _, _ = bam_mujoco.Simulator(braking_model()).rollout_log(log)
    gap = np.mean(np.abs(np.array(positions, dtype=float) - np.array(reference)))
    assert gap < TOLERANCE["lift_and_drop"]


def test_pendulum_without_mass():
    # Logs recorded without load have mass and arm_mass at 0
    total_mass, com_z, inertia = MujocoPendulum(
        {"mass": 0.0, "arm_mass": 0.0, "length": 0.1}
    ).inertial_params()
    assert 0.0 < total_mass < 1e-6 and com_z == 0.0 and inertia > 0

    from conftest import make_log

    log = make_log("sin_time_square", 2.0, 0.0, 0.0, 0.1, kp=8.0)
    model = load_model(motor_name="feetech_sts3215_12V", model="m6")
    from bam import simulate

    reference, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    model = load_model(motor_name="feetech_sts3215_12V", model="m6")
    positions, _, _ = bam_mujoco.Simulator(model, command_delay=True).rollout_log(log)
    positions = np.array(positions, dtype=float)
    assert np.all(np.isfinite(positions))
    assert np.mean(np.abs(positions - np.array(reference))) < DEFAULT_TOLERANCE


@pytest.mark.xfail(
    strict=True,
    reason="MujocoController calls mj_setConst, which resets qpos to qpos0",
)
def test_controller_keeps_the_initial_position():
    model = load_model(motor_name="xl330", model="m6")
    spec = MujocoPendulum({"mass": 0.1, "arm_mass": 0.01, "length": 0.1}).build_spec(
        "joint"
    )
    mj_model = spec.compile()
    mj_data = mujoco.MjData(mj_model)
    mj_data.qpos[0] = 0.8
    mujoco.mj_forward(mj_model, mj_data)
    bam_mujoco.MujocoController(model, "joint", mj_model, mj_data)
    assert mj_data.qpos[0] == pytest.approx(0.8)
