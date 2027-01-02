"""mjlab (MuJoCo Warp) backend. Skipped where mjlab is not installed (it needs
torch and MuJoCo Warp); run it on a machine with the mjlab extra."""

import types

import numpy as np
import pytest

pytest.importorskip("mjlab")
torch = pytest.importorskip("torch")

from bam.mjlab import BamActuator  # noqa: E402
from bam.model import load_model  # noqa: E402

from conftest import BUNDLED_PARAMS, DC_MOTORS, PARAMS_ROOT, SETUPS  # noqa: E402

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
    "params", [f"{motor}/m6.json" for motor in DC_MOTORS] + ["xl330/m1.json"]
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


def test_j288_simulator_matches_reference():
    # The J288 has its own actuator and simulator on mjlab, which replay its
    # firmware commands (see bam.unitree.mjlab)
    from bam.unitree.mjlab import J288Simulator

    from conftest import golden_logs
    from make_golden import rollout

    params = "unitree_j288/m6.json"
    logs = golden_logs(params)
    # A log with the per-step commands that bam.unitree.record writes: other
    # gains than those of the log, a speed target and a feedforward torque
    commands = logs["commands"] = golden_logs(params)["sin_time_square"]
    goals = [entry["goal_position"] for entry in commands["entries"]]
    speeds = np.gradient(goals, commands["dt"])
    for k, entry in enumerate(commands["entries"]):
        torque = 0.2 * np.sin(2 * np.pi * k * commands["dt"])
        entry.update(kp=0.97, kd=0.05, goal_speed=speeds[k], goal_torque=torque)

    simulator = J288Simulator(
        str(PARAMS_ROOT / params), command_delay=True, device=DEVICE
    )
    positions, _, _ = simulator.rollout_logs(list(logs.values()))
    for (trajectory, log), sim in zip(logs.items(), positions):
        gap = np.mean(np.abs(np.array(sim) - rollout(params, log)))
        assert gap < TOLERANCE.get(trajectory, DEFAULT_TOLERANCE), trajectory
    # The commands matter: without them the arm ends up somewhere else
    plain = rollout(params, logs["sin_time_square"])
    assert np.mean(np.abs(np.array(positions[-1]) - plain)) > 0.05


def test_j288_simulator_batch_with_very_light_pendulums():
    # As below, with the J288 simulator, which builds its own scene
    from bam.unitree.mjlab import J288Simulator

    from conftest import make_log

    params = str(PARAMS_ROOT / "unitree_j288/m6.json")
    normal = make_log("sin_time_square", 2.0, 0.4, 0.017, 0.15, kp=2.01, kd=0.05)
    empty = make_log("sin_time_square", 2.0, 0.0, 0.0, 0.1, kp=2.01, kd=0.05)
    simulator = J288Simulator(params, command_delay=True, device=DEVICE)
    alone, _, _ = simulator.rollout_logs([normal])
    batch, _, _ = simulator.rollout_logs([empty, normal])
    assert all(np.all(np.isfinite(p)) for p in batch)
    np.testing.assert_allclose(batch[1], alone[0], atol=1e-4)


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


def make_scene(num_envs, motor="feetech_sts3215_12V", *, model="m6", **cfg):
    """A scene of num_envs single-joint pendulums driven by a BamActuator."""
    import mujoco

    from bam.mjlab import BamActuatorCfg
    from bam.testbench_mujoco import Pendulum
    from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
    from mjlab.scene import Scene, SceneCfg
    from mjlab.sim import MujocoCfg, Simulation, SimulationCfg

    setup = SETUPS[motor]
    if "json_path" not in cfg:
        cfg.update(motor_name=motor, model=model)
    actuator_cfg = BamActuatorCfg(
        target_names_expr=(r".*",),
        kp_fw=setup["kp"],
        **cfg,
    )
    entity_cfg = EntityCfg(
        spec_fn=lambda: Pendulum(setup).build_spec("joint"),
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


@pytest.mark.parametrize("model", ["m1", "m2"])
def test_load_independent_actuator_does_not_scan_constraints(model, monkeypatch):
    def unexpected_scan(*args):
        pytest.fail("A load-independent model must not scan friction constraints")

    monkeypatch.setattr(BamActuator, "_dof_friction_force", unexpected_scan)
    scene, sim, robot, _ = make_scene(2, model=model)
    step(scene, sim, robot, torch.full((2, 1), 0.5, device=DEVICE), 3)
    assert torch.isfinite(robot.data.joint_pos).all()


@pytest.mark.parametrize("motor", DC_MOTORS)
def test_actuator_tracks_its_target(motor):
    # Each environment settles where the reference simulator does (a
    # proportional loop leaves a static error against gravity)
    from bam import simulate

    from conftest import motor_log, motor_model

    targets = [0.5, -0.3, 0.0]
    scene, sim, robot, _ = make_scene(len(targets), motor)
    step(scene, sim, robot, torch.tensor([[t] for t in targets], device=DEVICE), 400)
    positions = robot.data.joint_pos[:, 0].cpu().numpy()

    for target, position in zip(targets, positions):
        log = motor_log(motor, "nothing", 2.0)
        for entry in log["entries"]:
            entry["goal_position"] = target
            entry["torque_enable"] = True
        model = motor_model(motor)
        model.command_delay.value = 0.0
        reference, _, _ = simulate.Simulator(model).rollout_log(
            log, simulate_control=True
        )
        assert position == pytest.approx(reference[-1], abs=0.015)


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


@pytest.fixture
def xl330i(tmp_path):
    """The published XL330 parameters, for current-based position mode."""
    import json

    params = json.load(open(PARAMS_ROOT / "xl330/m6.json"))
    path = tmp_path / "xl330i.json"
    json.dump({**params, "actuator": "xl330i"}, open(path, "w"))
    return str(path)


def test_current_controlled_kd_matches_reference(xl330i):
    # Logs with different firmware gains, one of them without a D gain
    from bam import simulate
    from bam.mjlab import Simulator

    from conftest import make_log

    args = ("sin_time_square", 2.0, 0.1, 0.01, 0.1)
    logs = [
        make_log(*args, kp=400.0, vin=5.2, dt=0.002),
        make_log(*args, kp=200.0, kd=520.0, vin=5.2, dt=0.002),
        make_log(*args, kp=400.0, kd=850.0, vin=5.2, dt=0.002),
    ]
    positions, _, _ = Simulator(xl330i, command_delay=True, device=DEVICE).rollout_logs(
        logs
    )
    for log, sim in zip(logs, positions):
        reference, _, _ = simulate.Simulator(load_model(xl330i)).rollout_log(
            log, simulate_control=True
        )
        assert np.mean(np.abs(np.array(sim) - reference)) < DEFAULT_TOLERANCE


@pytest.mark.parametrize("kd_fw", [None, 570.0])
def test_kd_scale_of_a_current_controlled_actuator(xl330i, kd_fw):
    # kd_scale scales the firmware D gain if there is one, and the back-EMF otherwise
    scene, sim, robot, actuator = make_scene(
        2, "xl330", json_path=xl330i, kd_fw=kd_fw, vin=5.2
    )
    actuator.set_gains(torch.tensor([1]), kd_scale=torch.tensor([[2.0]], device=DEVICE))
    act = actuator._bam_model.actuator
    velocities = []
    original = act.compute_control

    def spy(q_target, q, dq, dt):
        velocities.append(dq.clone())
        return original(q_target, q, dq, dt)

    act.compute_control = spy
    step(scene, sim, robot, torch.full((2, 1), 0.5, device=DEVICE), 1)
    speed = robot.data.joint_vel.clone()
    assert torch.all(speed > 0)
    step(scene, sim, robot, torch.full((2, 1), 0.5, device=DEVICE), 1)
    if kd_fw is None:
        assert act.kd == 0.0
        expected = speed * torch.tensor([[1.0], [2.0]], device=DEVICE)
    else:
        assert act.kd.flatten().tolist() == [570.0, 1140.0]
        expected = speed
    torch.testing.assert_close(velocities[-1], expected)


def test_kd_fw_needs_an_actuator_with_a_d_gain():
    with pytest.raises(NotImplementedError):
        make_scene(1, kd_fw=8.0)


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


def test_j288_unpowered_joints_are_braked(monkeypatch):
    # Mode 0 shorts the windings of the J288. A joint is in mode 0 when its
    # environment is unpowered, or when it is disabled with set_enabled
    import bam.mjlab
    from bam.unitree.mjlab import J288BamActuator, J288BamActuatorCfg

    # make_scene builds its scene with the J288 config
    monkeypatch.setattr(bam.mjlab, "BamActuatorCfg", J288BamActuatorCfg)
    scene, sim, robot, actuator = make_scene(3, "unitree_j288")
    assert isinstance(actuator, J288BamActuator)
    target = torch.full((3, 1), 1.0, device=DEVICE)
    step(scene, sim, robot, target, 20)
    actuator.torque_enable[1] = False
    actuator.set_enabled(torch.tensor([2], device=DEVICE), False)
    velocity = robot.data.joint_vel[:, 0].cpu().numpy()
    step(scene, sim, robot, target, 1)
    ctrl = sim.data.ctrl[:, actuator.ctrl_ids][:, 0].cpu().numpy()
    gain = actuator._bam_model.actuator.braking_gain()
    assert velocity.min() > 0.5 and ctrl[0] > 0
    assert ctrl[1:] == pytest.approx(-gain * velocity[1:], rel=1e-5)


@pytest.mark.parametrize("params", ["feetech_sts3215_12V/m6.json", "mx64/m6.json"])
def test_simulator_reset_period_matches_reference(params):
    from bam import simulate
    from bam.mjlab import Simulator

    from conftest import golden_logs

    log = golden_logs(params)["sin_time_square"]
    for entry, t in zip(log["entries"], range(len(log["entries"]))):
        entry["position"] = 0.3 * np.sin(t * 0.01)  # a recording to re-sync to
    reference, _, _ = simulate.Simulator(load_model(str(PARAMS_ROOT / params))).rollout_log(
        log, reset_period=0.5, simulate_control=True
    )
    positions, _, _ = Simulator(
        str(PARAMS_ROOT / params), command_delay=True, device=DEVICE
    ).rollout_log(log, reset_period=0.5)
    assert np.mean(np.abs(np.array(positions) - np.array(reference))) < DEFAULT_TOLERANCE


def test_simulator_rejects_logs_with_different_timesteps():
    from bam.mjlab import Simulator

    from conftest import make_log

    simulator = Simulator(str(PARAMS_ROOT / "xl330/m1.json"), device=DEVICE)
    logs = [
        make_log("sin_sin", 0.5, 0.1, 0.0, 0.1, kp=400.0, dt=dt) for dt in (0.005, 0.01)
    ]
    with pytest.raises(ValueError):
        simulator.rollout_logs(logs)
    assert simulator.rollout_logs([]) == ([], [], [])


def test_voltage_drop_lowers_the_torque():
    def torque(**cfg):
        scene, sim, robot, actuator = make_scene(1, **cfg)
        step(scene, sim, robot, torch.full((1, 1), 1.5, device=DEVICE), 3)
        return abs(sim.data.ctrl[0, actuator.ctrl_ids].item())

    assert torque(vin_drop_resistance_range=(5.0, 5.0)) < torque()


def test_profile_acceleration_from_the_config():
    from bam.feetech.actuator import STS3215Actuator

    acceleration = STS3215Actuator.register_acceleration(254, 254)
    scene, sim, robot, actuator = make_scene(1, profile_acceleration=acceleration)
    assert actuator._bam_model.actuator.profile_acceleration == acceleration
    step(scene, sim, robot, torch.full((1, 1), 1.0, device=DEVICE), 10)
    # The firmware target accelerates at the profile acceleration from rest:
    # after 10 steps of 5 ms it is near a * t^2 / 2
    target = actuator._bam_model.actuator.q_target_smooth[0, 0].item()
    assert target == pytest.approx(acceleration * 0.05**2 / 2, rel=0.25)


def test_profile_acceleration_on_an_actuator_without_profile():
    from bam.mjlab import BamActuatorCfg

    with pytest.raises(NotImplementedError):
        cfg = BamActuatorCfg(
            motor_name="xl330", model="m1", target_names_expr=(r".*",),
            profile_acceleration=10.0,
        )  # fmt: skip
        cfg.build(None, [], [])


def test_joint_without_actuator_in_the_xml():
    # A joint that has no actuator in the model gets a motor actuator
    import mujoco

    from bam.mjlab import BamActuatorCfg
    from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
    from mjlab.scene import Scene, SceneCfg

    def spec():
        s = mujoco.MjSpec.from_string(
            "<mujoco><worldbody><body><joint name='free_joint' axis='1 0 0'/>"
            "<geom size='.05' mass='0.2' pos='0 0 -0.1'/></body></worldbody></mujoco>"
        )
        return s

    cfg = BamActuatorCfg(motor_name="xl330", model="m1", target_names_expr=(r".*",))
    entity = EntityCfg(
        spec_fn=spec, articulation=EntityArticulationInfoCfg(actuators=(cfg,))
    )
    scene = Scene(SceneCfg(num_envs=1, terrain=None, entities={"r": entity}), DEVICE)
    mj_model = scene.compile()
    assert mj_model.nu == 1
    assert mj_model.dof_armature[0] == pytest.approx(
        load_model(motor_name="xl330", model="m1").armature.value
    )
