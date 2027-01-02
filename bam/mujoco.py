# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import numpy as np
import mujoco
import json
from copy import copy
from .model import Model, load_model_from_dict
from .simulate import fractional_delay_shift
from .testbench_mujoco import Pendulum


class MujocoController:
    """
    A MujocoController is a class allowing to apply the torque and update frictions
    from the computed model during a simulation.

    :param bam.Model model: Model to use (can be loaded using load_model)
    :param str actuator: Actuator to control. The actuated joint properties will be updated. This can be a list of actuators
    :param mujoco.MjModel mujoco_model: The mujoco model
    :param mujoco.MjData mujoco_data: The mujoco data
    :param float | None vin_drop_resistance: The battery + wire resistance [Ohm], if not None the
        voltage will be reduced by vin_drop_resistance * current, where the battery current [A] is
        estimated from the previous step as max(0, sum(duty_cycle * torque) / kt). The duty cycle
        factor converts motor current to supply current (the H-bridge acts as a buck stage); the
        sum is taken over the shared bus before clamping, so a regenerating joint offsets a
        driving one.
    :param float | None vin_min: the minimum voltage, if not None the voltage will not go below this value
    """

    def __init__(
        self,
        model: Model,
        actuator: str,
        mujoco_model: mujoco.MjModel,
        mujoco_data: mujoco.MjData,
        vin_drop_resistance: float | None = None,
        vin_min: float | None = None,
    ):
        self.model = model
        self.actuator = np.atleast_1d(actuator)
        self.mujoco_model = mujoco_model
        self.mujoco_data = mujoco_data
        self.vin_drop_resistance = vin_drop_resistance
        self.vin_min = vin_min

        self.dofs = []
        self.q_target = np.zeros(len(self.actuator))
        # Whether the actuators are powered. When False, the torque is still
        # computed by the actuator (some H-bridges brake the motor when torque is
        # off), as in the reference simulator
        self.torque_enable = True
        # Control signal computed by the last update(), and internal state of the
        # actuator control law. Both are kept per controller, since several
        # controllers may share the same Model (see Actuator.stateful and reset())
        self.control = None
        self.actuator_state = None
        self.dof_to_q_target = {}
        for i, name in enumerate(self.actuator):
            self.dof_to_q_target[name] = i

        self.last_ts = mujoco_data.time

        # Actuator indexes (ctrl)
        self.act_indexes = [
            self.mujoco_model.actuator(name).id for name in self.actuator
        ]
        # Joint indexes of each actuator's transmission
        # Retrieved using the first element of the trnid
        self.joint_indexes = [
            self.mujoco_model.actuator(name).trnid[0] for name in self.actuator
        ]
        # Qpos indexes (qpos)
        self.qpos_indexes = self.mujoco_model.jnt_qposadr[self.joint_indexes]
        self.dof_indexes = self.mujoco_model.jnt_dofadr[self.joint_indexes]

        # Setting the armature
        self.mujoco_model.dof_armature[self.dof_indexes] = (
            model.actuator.get_extra_inertia()
        )
        # mj_setConst evaluates the model at qpos0 and leaves qpos there: keep
        # the state the user may have set before creating the controller
        qpos = self.mujoco_data.qpos.copy()
        mujoco.mj_setConst(self.mujoco_model, self.mujoco_data)
        self.mujoco_data.qpos[:] = qpos
        mujoco.mj_forward(self.mujoco_model, self.mujoco_data)

    def reset(self) -> None:
        """Reset the state this controller keeps across updates.

        Call it whenever the simulation state is reset (the actuator's control
        law can be stateful, see :attr:`bam.actuator.Actuator.stateful`). This is
        what makes a reset effective here: the state is kept per controller (see
        :meth:`update`), so resetting the shared :class:`~bam.model.Model` alone
        would be overwritten by this controller at the next update.
        """
        self.actuator_state = None
        self.control = None
        self.last_ts = self.mujoco_data.time

    def get_q_target(self, name: str) -> float:
        """Return the current target position for a named actuator [rad].

        :param name: Actuator name as passed to the constructor.
        """
        return self.q_target[self.dof_to_q_target[name]]

    def set_q_target(self, name: str, q_target: float):
        """Set the target position for a named actuator.

        :param name: Actuator name as passed to the constructor.
        :param q_target: Desired joint angle [rad].
        """
        self.q_target[self.dof_to_q_target[name]] = q_target

    def update(self):
        """
        Update the controlled actuator(s) data:
        - Torque to apply
        - Friction parameters
        - Damping
        """
        q = self.mujoco_data.qpos[self.qpos_indexes]
        dq = self.mujoco_data.qvel[self.dof_indexes]

        # Apply the voltage drop across the battery + wire resistance. The battery
        # current is estimated from the previous step's actuator torques and duty
        # cycles: the H-bridge is a buck stage, so the motor draws torque / kt
        # continuously but the battery only sources it during the PWM on-time,
        # giving I_bat = duty * torque / kt. The product is signed (duty and torque
        # of opposite sign = the joint brakes and returns current to the bus), and
        # the joints share a supply, so the sum is taken before clamping at zero.
        act = self.model.actuator
        vin_orig = act.vin
        duty_cycle = getattr(act, "duty_cycle", None)
        if self.vin_drop_resistance is not None and duty_cycle is not None:
            current = np.sum(
                duty_cycle
                * self.mujoco_data.qfrc_actuator[self.dof_indexes]
                / self.model.kt.value
            )
            current = max(current, 0.0)  # Only consider positive current draw
            vin_eff = vin_orig - self.vin_drop_resistance * current
            # The supply voltage can not become negative, whatever the estimated
            # current (it is estimated from the previous step)
            vin_eff = max(vin_eff, 0.0 if self.vin_min is None else self.vin_min)
            act.vin = vin_eff

        # Time going backwards means that the simulation was reset (for instance
        # with mj_resetData) without calling reset(): do it, so that a stateful
        # control law restarts from the current state
        if self.mujoco_data.time < self.last_ts:
            self.reset()

        # Computing the control signal (when the actuator defines a max_current,
        # the firmware current limiter is applied here as a duty-cycle constraint)
        dt = self.mujoco_data.time - self.last_ts
        self.last_ts = self.mujoco_data.time
        if dt <= 0.0 and getattr(act, "profile_acceleration", None) is not None:
            # First update (or first one after a reset): no time has elapsed yet,
            # but a firmware profile has to advance over the step about to be
            # taken, as it does in the reference simulator
            dt = self.mujoco_model.opt.timestep
        # A stateful control law keeps its state on the actuator, which is shared
        # with any other controller using the same Model: swap in our own state
        # around the call.
        if act.stateful:
            act.set_state(self.actuator_state)
        control = act.compute_control(self.q_target, q, dq, dt)
        if act.stateful:
            self.actuator_state = act.get_state()
        # Kept for inspection: compute_control must not be called a second time
        # just to know what was applied, as that would advance the state twice.
        self.control = control

        # Computing the applied torque
        torque = act.compute_torque(control, self.torque_enable, q, dq)

        # Restore original vin
        if self.vin_drop_resistance is not None:
            act.vin = vin_orig

        # Applying the torque
        self.mujoco_data.ctrl[self.act_indexes] = torque

        # Updating friction parameters
        torque_external = (
            -self.mujoco_data.qfrc_bias[self.dof_indexes]
            + self.mujoco_data.qfrc_constraint[self.dof_indexes]
        )

        # Repeats the ids (now N_id x N_efc)
        efc_id_repeated = np.repeat(
            [self.mujoco_data.efc_id], len(self.actuator), axis=0
        )
        # Repeat the indexes (now N_id x N_efc)
        id_repeated = np.repeat(
            [self.dof_indexes], len(self.mujoco_data.efc_id), axis=0
        ).T
        # Do the batched test (element wise)
        selector = efc_id_repeated == id_repeated
        # Use * as a logical and
        selector = selector * (
            self.mujoco_data.efc_type == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF.value
        )
        # Sum the forces
        friction_force = np.sum(self.mujoco_data.efc_force * selector, axis=1)

        torque_external -= friction_force
        torque_actuator = self.mujoco_data.qfrc_actuator[self.dof_indexes]

        # Updating friction parameters
        frictionloss, damping = self.model.compute_frictions(
            torque_actuator, torque_external, dq
        )

        # Updating damping and frictionloss
        self.mujoco_model.dof_frictionloss[self.dof_indexes] = frictionloss
        self.mujoco_model.dof_damping[self.dof_indexes] = damping


class Simulator:
    """MuJoCo mirror of :class:`bam.simulate.Simulator`.

    Rolls out a BAM model against the same testbench, but uses MuJoCo physics
    (from :class:`bam.testbench_mujoco.Pendulum`) instead of the hand-written
    Euler integrator, with the actuator driven by a :class:`MujocoController`.

    Vectorization is handled the naive way: one independent ``(MjModel, MjData,
    MujocoController)`` triplet is created per environment and they are ticked
    one by one. This is intentionally not efficient — the point of this
    simulator is to validate that the MuJoCo spec and the controller reproduce
    the reference simulation.

    :param model: BAM friction model to simulate.
    :param actuator: Name used for the hinge joint and the motor actuator in
        the generated spec (and the name the :class:`MujocoController` controls).
    :param command_delay: If ``True``, apply the model's ``command_delay``
        parameter (the rig transport lag) by shifting the recorded goal-position
        sequence in time, exactly as the reference simulator does. Defaults to
        ``False`` so the raw goals are used unless a caller opts in.
    """

    def __init__(
        self, model: Model, actuator: str = "pendulum", command_delay: bool = False
    ):
        self.model = model
        self.actuator = actuator
        self.command_delay = command_delay
        # One entry per environment: (mujoco_model, mujoco_data, controller)
        self.instances: list[tuple] = []
        self.t = 0.0

    def _build_spec(self) -> mujoco.MjSpec:
        testbench = self.model.actuator.testbench
        if testbench is None:
            raise RuntimeError(
                "No testbench set on the actuator. Call model.actuator.load_log(log) "
                "(or set model.actuator.testbench) before building the simulator."
            )
        pendulum = Pendulum(
            {
                "mass": testbench.mass,
                "arm_mass": testbench.arm_mass,
                "length": testbench.length,
            }
        )
        return pendulum.build_spec(self.actuator, q_offset=self.model.q_offset.value)

    def reset(self, q: float = 0.0, dq: float = 0.0):
        """(Re)build the environments and reset them to a given state.

        ``q`` and ``dq`` may be scalars or arrays; the number of environments is
        the length of the (broadcast) inputs.

        :param q: Initial joint angle(s) [rad].
        :param dq: Initial joint velocity(ies) [rad/s].
        """
        q = np.atleast_1d(np.asarray(q, dtype=float))
        dq = np.atleast_1d(np.asarray(dq, dtype=float))
        n = max(len(q), len(dq))
        q = np.broadcast_to(q, (n,))
        dq = np.broadcast_to(dq, (n,))

        self.model.reset()
        spec = self._build_spec()

        self.instances = []
        for i in range(n):
            mujoco_model = spec.compile()
            mujoco_data = mujoco.MjData(mujoco_model)
            controller = MujocoController(
                self.model, self.actuator, mujoco_model, mujoco_data
            )
            mujoco_data.qpos[controller.qpos_indexes] = q[i]
            mujoco_data.qvel[controller.dof_indexes] = dq[i]
            mujoco.mj_forward(mujoco_model, mujoco_data)
            # Seed the target with the initial position so the arm starts at rest
            controller.q_target = mujoco_data.qpos[controller.qpos_indexes]
            self.instances.append((mujoco_model, mujoco_data, controller))

        self.t = 0.0

    def _pack(self, values: list):
        """Return a scalar for a single environment, else a numpy array."""
        if len(values) == 1:
            return values[0]
        return np.array(values)

    @property
    def q(self):
        """Current joint angle(s) [rad] (scalar if a single environment)."""
        return self._pack(
            [data.qpos[ctrl.qpos_indexes][0] for _, data, ctrl in self.instances]
        )

    @property
    def dq(self):
        """Current joint velocity(ies) [rad/s] (scalar if a single environment)."""
        return self._pack(
            [data.qvel[ctrl.dof_indexes][0] for _, data, ctrl in self.instances]
        )

    @property
    def control(self):
        """Control signal applied at the last :meth:`step` (scalar if single env).

        ``None`` before the first step, or if the actuator's control law returns
        ``None`` (e.g. a torque-controlled actuator).
        """
        controls = [ctrl.control for _, _, ctrl in self.instances]
        if any(control is None for control in controls):
            return None
        return self._pack([control[0] for control in controls])

    def step(self, goal_position, torque_enable, dt: float):
        """Advance every environment by one timestep.

        Unlike :meth:`bam.simulate.Simulator.step` (which is fed a raw control
        signal), the actuator here is a position controller: the input is the
        goal position and the :class:`MujocoController` computes the control and
        the applied torque internally.

        :param goal_position: Target joint angle(s) [rad], scalar or per-environment.
        :param torque_enable: Whether the actuator is powered (scalar or per-env).
            When ``False`` the actuator computes the torque it applies unpowered
            (zero for most of them, a braking torque for some), as in the
            reference simulator.
        :param dt: Timestep [s].
        """
        goal_position = np.broadcast_to(
            np.atleast_1d(np.asarray(goal_position, dtype=float)),
            (len(self.instances),),
        )
        torque_enable = np.broadcast_to(
            np.atleast_1d(np.asarray(torque_enable)), (len(self.instances),)
        )

        for i, (mujoco_model, mujoco_data, controller) in enumerate(self.instances):
            mujoco_model.opt.timestep = dt
            controller.set_q_target(self.actuator, goal_position[i])
            controller.torque_enable = bool(torque_enable[i])
            controller.update()
            mujoco.mj_step(mujoco_model, mujoco_data)

        self.t += dt

    def rollout_log(self, log: dict, reset_period: float = None):
        """Roll out the model against a recorded log and return predicted trajectories.

        Mirrors :meth:`bam.simulate.Simulator.rollout_log`, but drives the
        actuator through the :class:`MujocoController` (position control from the
        recorded ``goal_position``), so it is equivalent to the reference
        simulator's ``simulate_control=True`` mode.

        :param log: Processed log dict (see :meth:`bam.logs.Logs.make_batch`).
        :param reset_period: If set, re-synchronize the state to the log at this
            interval [s].
        :returns: Tuple ``(positions, velocities, controls)`` — lists of values
            at each timestep. ``controls`` are the voltages/currents computed by
            the controller.
        """
        positions = []
        velocities = []
        controls = []

        dt = log["dt"]
        self.model.actuator.load_log(log)

        first_entry = log["entries"][0]
        self.reset(
            first_entry["position"],
            first_entry["speed"] if "speed" in first_entry else 0.0,
        )

        # Optional command delay: shift the recorded goal sequence in time, same
        # as the reference simulator (:class:`bam.simulate.Simulator`).
        cmd_delay = getattr(self.model, "command_delay", None)
        delayed_goal = None
        if self.command_delay and cmd_delay is not None and cmd_delay.value > 0.0:
            dt_scalar = float(np.asarray(dt).reshape(-1)[0])
            goal = np.stack([e["goal_position"] for e in log["entries"]])
            delayed_goal = fractional_delay_shift(goal, cmd_delay.value, dt_scalar)

        reset_period_t = 0.0
        for k, entry in enumerate(log["entries"]):
            reset_period_t += dt
            if reset_period is not None and reset_period_t > reset_period:
                reset_period_t = 0.0
                self.reset(entry["position"], entry["speed"])

            positions.append(copy(self.q))
            velocities.append(copy(self.dq))

            goal_k = (
                delayed_goal[k] if delayed_goal is not None else entry["goal_position"]
            )

            self.step(goal_k, entry["torque_enable"], dt)

            # Control applied by the controller during this step (computed from the
            # pre-step state). It is read back rather than recomputed here: the
            # actuator control law can be stateful, and calling it twice per
            # timestep would advance that state twice.
            controls.append(copy(self.control))

        return positions, velocities, controls


def load_config(
    path: str,
    mujoco_model: mujoco.MjModel,
    mujoco_data: mujoco.MjData,
    kp: float,
    vin: float,
    kd: float | None = None,
) -> tuple:
    """
    Loads a BAM configuration file and returns the list of controllers and the mapping dicts.

    Args:
        path (str): path to the configuration file
        mujoco_model (mujoco.MjModel): the mujoco model
        mujoco_data (mujoco.MjData): the mujoco data
        kp (float): the proportional gain
        vin (float): the input voltage
        kd (float): the derivative gain, for the actuators that model one. None
            keeps the default of each actuator class

    Returns:
        list: list of controllers, dofs to model mapping, dofs to id mapping
    """
    bam_controllers = {}
    dof_to_bam_controller = {}
    with open(path) as f:
        data = json.load(f)
        for key, value in data.items():
            dofs = value["dofs"]
            for dof in dofs:
                dof_to_bam_controller[dof] = key

            model = load_model_from_dict(value["model"])
            model.actuator.kp = kp
            model.actuator.vin = vin
            if kd is not None:
                if not hasattr(model.actuator, "kd"):
                    raise NotImplementedError(
                        f"{type(model.actuator).__name__} does not model a "
                        f"firmware D gain (group {key!r})"
                    )
                model.actuator.kd = kd
            # Optional overrides of the firmware constants calibrated in the
            # actuator class (duty cycle per unit of kp * error, and maximum duty)
            if "error_gain" in value:
                model.actuator.error_gain = value["error_gain"]
            if "max_pwm" in value:
                model.actuator.max_pwm = value["max_pwm"]

            bam_controllers[key] = MujocoController(
                model, dofs, mujoco_model, mujoco_data
            )
            bam_controllers[key].dofs = dofs

    return bam_controllers, dof_to_bam_controller
