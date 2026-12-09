"""mjlab (MuJoCo Warp) backend. Skipped where mjlab is not installed (it needs
torch and MuJoCo Warp); run it on a machine with the mjlab extra."""

import types

import numpy as np
import pytest

pytest.importorskip("mjlab")
torch = pytest.importorskip("torch")

from bam.mjlab import BamActuator  # noqa: E402
from bam.model import load_model  # noqa: E402

from conftest import BUNDLED_PARAMS, PARAMS_ROOT  # noqa: E402

DC_MOTOR_PARAMS = [p for p in BUNDLED_PARAMS if not p.startswith("erob")]


@pytest.mark.parametrize("params", DC_MOTOR_PARAMS)
def test_friction_budget_matches_the_model(params):
    # The vectorized friction budget of BamActuator is the one of
    # bam.model.Model.compute_frictions
    model = load_model(str(PARAMS_ROOT / params))
    actuator = types.SimpleNamespace(_bam_model=model, friction_scale=None)

    rng = np.random.default_rng(0)
    motor, external, dq = rng.normal(scale=[[1.0], [1.0], [2.0]], size=(3, 500))
    if model.stribeck:
        stribeck = np.exp(
            -(np.abs(dq / model.dtheta_stribeck.value) ** model.alpha.value)
        )
    else:
        stribeck = np.zeros_like(dq)

    t = lambda x: torch.as_tensor(x, dtype=torch.float64)  # noqa: E731
    budget = BamActuator._compute_friction_budget(
        actuator, t(motor), t(external), t(stribeck)
    )
    expected, _ = model.compute_frictions(motor, external, dq)
    np.testing.assert_allclose(budget.numpy(), expected, rtol=1e-12, atol=1e-12)


DEVICE = "cuda" if torch.cuda.is_available() else "cpu"

#: Mean position difference allowed with the reference simulator [rad]
TOLERANCE = {"lift_and_drop": 0.010}
DEFAULT_TOLERANCE = 0.003


@pytest.mark.parametrize(
    "params", ["feetech_sts3215_12V/m6.json", "xl330/m6.json", "mx64/m4.json"]
)
def test_simulator_matches_reference(params):
    from bam.mjlab import Simulator

    from conftest import golden_logs
    from make_golden import rollout

    logs = golden_logs(params)
    simulator = Simulator(str(PARAMS_ROOT / params), command_delay=True, device=DEVICE)
    positions, _, _ = simulator.rollout_logs(list(logs.values()))
    for (trajectory, log), sim in zip(logs.items(), positions):
        gap = np.mean(np.abs(np.array(sim) - rollout(params, log)))
        assert gap < TOLERANCE.get(trajectory, DEFAULT_TOLERANCE), trajectory


def test_simulator_batch_with_very_light_pendulums():
    # A very light pendulum (a log recorded without load) must not affect the
    # other logs of the batch
    from bam.mjlab import Simulator

    from conftest import make_log

    params = str(PARAMS_ROOT / "feetech_sts3215_12V/m6.json")
    normal = make_log("sin_time_square", 2.0, 0.2, 0.01, 0.15, kp=8.0)
    light = make_log("sin_time_square", 2.0, 0.0, 1e-6, 0.01, kp=8.0)
    empty = make_log("sin_time_square", 2.0, 0.0, 0.0, 0.15, kp=8.0)
    simulator = Simulator(params, command_delay=True, device=DEVICE)
    alone, _, _ = simulator.rollout_logs([normal])
    batch, _, _ = simulator.rollout_logs([light, normal, empty])
    assert all(np.all(np.isfinite(p)) for p in batch)
    np.testing.assert_allclose(batch[1], alone[0], atol=1e-4)


def make_scene(num_envs, **cfg):
    """A scene of num_envs single-joint pendulums driven by a BamActuator."""
    import mujoco

    from bam.mjlab import BamActuatorCfg
    from bam.testbench_mujoco import Pendulum
    from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
    from mjlab.scene import Scene, SceneCfg
    from mjlab.sim import MujocoCfg, Simulation, SimulationCfg

    actuator_cfg = BamActuatorCfg(
        motor_name="feetech_sts3215_12V",
        model="m6",
        target_names_expr=(r".*",),
        kp_fw=16.0,
        vin=12.0,
        **cfg,
    )
    entity_cfg = EntityCfg(
        spec_fn=lambda: Pendulum(
            {"mass": 0.2, "arm_mass": 0.01, "length": 0.15}
        ).build_spec("joint"),
        articulation=EntityArticulationInfoCfg(actuators=(actuator_cfg,)),
    )
    scene = Scene(
        SceneCfg(num_envs=num_envs, terrain=None, entities={"robot": entity_cfg}),
        DEVICE,
    )
    mj_model = scene.compile()
    sim = Simulation(
        num_envs=num_envs,
        cfg=SimulationCfg(mujoco=MujocoCfg(timestep=0.005)),
        model=mj_model,
        device=DEVICE,
    )
    scene.initialize(sim.mj_model, sim.model, sim.data)
    sim.expand_model_fields(("dof_frictionloss", "dof_damping"))
    robot = scene["robot"]
    return scene, sim, robot, robot.actuators[0]


def step(scene, sim, robot, target, steps):
    for _ in range(steps):
        robot.set_joint_position_target(target)
        scene.write_data_to_sim()
        sim.step()
        scene.update(dt=0.005)


def test_actuator_tracks_its_target():
    scene, sim, robot, _ = make_scene(3)
    target = torch.tensor([[0.5], [-0.3], [0.0]], device=DEVICE)
    step(scene, sim, robot, target, 400)
    np.testing.assert_allclose(
        robot.data.joint_pos.cpu().numpy(), target.cpu().numpy(), atol=0.05
    )


def test_partial_reset_reseeds_the_firmware_target():
    # After a reset of some environments, the STS3215 internal target of those
    # environments follows their new position, the others are untouched
    scene, sim, robot, actuator = make_scene(2)
    step(scene, sim, robot, torch.full((2, 1), 0.8, device=DEVICE), 200)
    before = actuator._bam_model.actuator.q_target_smooth.clone()

    env = torch.tensor([1], device=DEVICE)
    zero = torch.zeros(1, 1, device=DEVICE)
    robot.write_joint_state_to_sim(zero, zero, env_ids=env)
    scene.reset(env)
    step(scene, sim, robot, torch.full((2, 1), 0.0, device=DEVICE), 1)
    after = actuator._bam_model.actuator.q_target_smooth
    # env 1 was re-seeded at its new position (0) before moving towards 0
    assert abs(after[1, 0].item()) < 1e-3
    # env 0 kept moving from where it was
    assert after[0, 0].item() < before[0, 0].item()
    assert after[0, 0].item() > 0.5


def test_gains_per_environment():
    scene, sim, robot, actuator = make_scene(2)
    actuator.set_gains(torch.tensor([1]), kp_scale=torch.tensor([[0.1]], device=DEVICE))
    step(scene, sim, robot, torch.full((2, 1), 1.0, device=DEVICE), 40)
    pos = robot.data.joint_pos[:, 0]
    # The low-gain environment lags behind
    assert pos[1].item() < pos[0].item()
    actuator.reset_gains(torch.tensor([1]))
    assert actuator.kp_scale[1, 0].item() == 1.0


def test_randomization_ranges():
    scene, sim, robot, actuator = make_scene(
        64, vin_range=(10.0, 13.0), friction_scale_range=(0.8, 1.2)
    )
    vin = actuator.vin_tensor.cpu().numpy()
    scale = actuator.friction_scale.cpu().numpy()
    assert vin.min() >= 10.0 and vin.max() <= 13.0 and vin.std() > 0
    assert scale.min() >= 0.8 and scale.max() <= 1.2 and scale.std() > 0


def test_unpowered_environments_apply_no_torque():
    scene, sim, robot, actuator = make_scene(2)
    actuator.torque_enable[1] = False
    step(scene, sim, robot, torch.full((2, 1), 1.0, device=DEVICE), 5)
    ctrl = sim.data.ctrl[:, actuator.ctrl_ids].cpu().numpy()
    assert abs(ctrl[0, 0]) > 0 and ctrl[1, 0] == 0
