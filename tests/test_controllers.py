"""MujocoController in a user model: configuration file, several controllers,
battery voltage drop, and the testbench q_offset."""

import json

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from bam import mujoco as bam_mujoco  # noqa: E402
from bam.model import load_model  # noqa: E402
from bam.testbench import Pendulum  # noqa: E402
from bam.testbench_mujoco import Pendulum as MujocoPendulum  # noqa: E402

from conftest import DC_MOTORS, MOTORS, PARAMS_ROOT, SETUPS, motor_model  # noqa: E402

TWO_JOINTS = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <body name="a">
      <joint name="j1" type="hinge" axis="1 0 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.1" size="0.01" mass="0.2"/>
    </body>
    <body name="b" pos="1 0 0">
      <joint name="j2" type="hinge" axis="1 0 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.1" size="0.01" mass="0.2"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="j1" joint="j1"/>
    <motor name="j2" joint="j2"/>
  </actuator>
</mujoco>
"""


def two_joints():
    mj_model = mujoco.MjModel.from_xml_string(TWO_JOINTS)
    return mj_model, mujoco.MjData(mj_model)


def run(controllers, mj_model, mj_data, targets, steps=300):
    for _ in range(steps):
        for controller in controllers:
            for name in controller.actuator:
                controller.set_q_target(name, targets[name])
            controller.update()
        mujoco.mj_step(mj_model, mj_data)
    return mj_data.qpos.copy()


def test_load_config(tmp_path):
    params = json.load(open(PARAMS_ROOT / "mx64/m1.json"))
    config = {
        "first": {"dofs": ["j1"], "model": params},
        "second": {"dofs": ["j2"], "model": params, "max_pwm": 0.5},
    }
    json.dump(config, open(tmp_path / "config.json", "w"))
    mj_model, mj_data = two_joints()
    controllers, dof_to_controller = bam_mujoco.load_config(
        str(tmp_path / "config.json"), mj_model, mj_data, kp=32.0, vin=12.0
    )
    assert dof_to_controller == {"j1": "first", "j2": "second"}
    first = controllers["first"].model.actuator
    second = controllers["second"].model.actuator
    assert (first.kp, first.vin) == (32.0, 12.0)
    # The calibrated constants are kept unless overridden
    assert first.error_gain == pytest.approx(0.158)
    assert first.max_pwm == pytest.approx(0.9625)
    assert second.max_pwm == 0.5

    qpos = run(controllers.values(), mj_model, mj_data, {"j1": 0.5, "j2": 0.5})
    assert qpos == pytest.approx([0.5, 0.5], abs=0.05)


@pytest.mark.parametrize("motor", MOTORS)
def test_one_controller_for_several_joints(motor):
    # One controller drives two joints, each towards its own target
    model = motor_model(motor)
    mj_model, mj_data = two_joints()
    controller = bam_mujoco.MujocoController(model, ["j1", "j2"], mj_model, mj_data)
    qpos = run([controller], mj_model, mj_data, {"j1": 0.4, "j2": -0.3})
    # Most of the way to the targets (a proportional loop leaves a static error)
    assert 0.4 * 0.4 < qpos[0] < 0.45 and -0.35 < qpos[1] < -0.4 * 0.3


@pytest.mark.parametrize("motor", MOTORS)
def test_controllers_sharing_a_model_are_independent(motor):
    # Two controllers driving two joints with the same Model must behave as
    # with two separate models, even for a stateful control law (STS3215)
    targets = {"j1": 0.6, "j2": -0.4}

    def simulate(shared: bool):
        mj_model, mj_data = two_joints()
        first = motor_model(motor)
        second = first if shared else motor_model(motor)
        controllers = [
            bam_mujoco.MujocoController(first, "j1", mj_model, mj_data),
            bam_mujoco.MujocoController(second, "j2", mj_model, mj_data),
        ]
        return run(controllers, mj_model, mj_data, targets)

    np.testing.assert_array_equal(simulate(True), simulate(False))


@pytest.mark.parametrize("motor", DC_MOTORS)
def test_voltage_drop_lowers_the_torque(motor):
    def first_torques(resistance):
        model = motor_model(motor, "m1")
        mj_model, mj_data = two_joints()
        controller = bam_mujoco.MujocoController(
            model, ["j1", "j2"], mj_model, mj_data, vin_drop_resistance=resistance
        )
        voltages = []
        original = model.actuator.compute_control

        def spy(*args):
            voltages.append(float(np.min(model.actuator.vin)))
            return original(*args)

        model.actuator.compute_control = spy
        torques = []
        for _ in range(5):
            controller.set_q_target("j1", 1.0)
            controller.set_q_target("j2", 1.0)
            controller.update()
            torques.append(mj_data.ctrl.sum())
            mujoco.mj_step(mj_model, mj_data)
        return np.array(torques), min(voltages)

    nominal, _ = first_torques(None)
    lowered, _ = first_torques(0.2)
    # The drop needs a current estimate, from the previous step: the torques are
    # the same until a current flows (the STS3215 firmware target starts at the
    # current position, so its first torque is 0). At the first difference, the
    # state is still the same and the drop lowers the torque (later, the joints
    # move at different speeds, and their back-EMF differs)
    differ = np.flatnonzero(lowered != nominal)
    assert len(differ) > 0
    first = differ[0]
    assert first <= 2
    assert lowered[first] < nominal[first]
    # With an unrealistic resistance, the supply voltage still stays positive
    _, lowest = first_torques(100.0)
    assert lowest >= 0.0


def test_vin_min_bounds_the_voltage_drop():
    model = load_model(motor_name="mx64", model="m1")
    mj_model, mj_data = two_joints()
    controller = bam_mujoco.MujocoController(
        model, ["j1", "j2"], mj_model, mj_data, vin_drop_resistance=100.0, vin_min=10.0
    )
    seen = []
    original = model.actuator.compute_control

    def spy(*args):
        seen.append(float(np.min(model.actuator.vin)))
        return original(*args)

    model.actuator.compute_control = spy
    run([controller], mj_model, mj_data, {"j1": 1.0, "j2": 1.0}, steps=20)
    assert min(seen) == pytest.approx(10.0)
    # And the nominal voltage is restored after each update
    assert model.actuator.vin == 15.0


@pytest.mark.parametrize("q_offset", [-0.1, 0.0, 0.15])
def test_pendulum_spec_applies_q_offset(q_offset):
    log = {"mass": 0.3, "arm_mass": 0.02, "length": 0.12}
    mj_model = MujocoPendulum(log).build_spec(q_offset=q_offset).compile()
    mj_data = mujoco.MjData(mj_model)
    q = 0.5
    mj_data.qpos[0] = q
    mujoco.mj_forward(mj_model, mj_data)
    # Gravity is evaluated at q + q_offset, as in the reference simulator
    expected = Pendulum(log).compute_bias(q + q_offset, 0.0)
    assert -mj_data.qfrc_bias[0] == pytest.approx(expected, rel=1e-6)


@pytest.mark.parametrize("call_reset", [True, False])
@pytest.mark.parametrize("motor", MOTORS)
def test_controller_after_a_simulation_reset(motor, call_reset):
    # After mj_resetData, the controller restarts from the current state (for the
    # STS3215, its firmware target), whether or not controller.reset() is called
    model = motor_model(motor)
    setup = SETUPS[motor]
    spec = MujocoPendulum(setup).build_spec("joint")
    mj_model = spec.compile()
    mj_data = mujoco.MjData(mj_model)
    controller = bam_mujoco.MujocoController(model, "joint", mj_model, mj_data)
    run([controller], mj_model, mj_data, {"joint": 1.0}, steps=400)

    mujoco.mj_resetData(mj_model, mj_data)
    mujoco.mj_forward(mj_model, mj_data)
    if call_reset:
        controller.reset()
    run([controller], mj_model, mj_data, {"joint": 0.0}, steps=100)
    assert abs(mj_data.qpos[0]) < 0.01
