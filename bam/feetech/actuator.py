# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

from __future__ import annotations

import numpy as np
from typing import TYPE_CHECKING, Union
from bam.message import yellow, print_parameter, bright
from bam.actuator import VoltageControlledActuator
from bam.parameter import Parameter
from bam.testbench import Testbench, Pendulum

if TYPE_CHECKING:
    from bam.actuator import ArrayLike


class STS3215Actuator(VoltageControlledActuator):
    """
    Feetech STS3215 (7.4V and 12V versions)

    The firmware rate-limits the target position it feeds to its P controller,
    which makes :meth:`compute_control` stateful (see :attr:`q_target_smooth`).

    The firmware can also limit the acceleration of that internal target (its
    acceleration profile, registers 41, 85 and 86). This is not modelled unless
    :attr:`profile_acceleration` is set, see :meth:`register_acceleration`.

    :param testbench_class: Testbench class (see :class:`~bam.actuator.Actuator`).
    :param vin: Supply voltage [V].
    :param profile_acceleration: Acceleration of the firmware profile [rad/s^2].
        ``None`` (default) → the profile is not modelled.
    """

    stateful = True

    #: Acceleration of the firmware profile for one register unit [rad/s^2]
    #: (100 steps/s^2, with 4096 steps per turn)
    ACCELERATION_UNIT = 100 * 2 * np.pi / 4096

    def __init__(
        self,
        testbench_class: Testbench,
        vin: float = 7.4,
        profile_acceleration: float | None = None,
    ):
        super().__init__(
            testbench_class,
            vin=vin,
            kp=32,
            # This gain, if multiplied by a position error and firmware KP, gives duty cycle
            # It was determined using an oscilloscope and STS3215 actuators
            # here, firmware_kp = kp
            error_gain=0.166,
            # self.error_gain = 0.001 * np.rad2deg(1.0)
            # Maximum allowable duty cycle, also determined with oscilloscope
            max_pwm=0.97,  # TODO, but can we assume 1.0 ?
        )

        self.default_max_velocity = (3400 * 2 * np.pi) / 4096

        # Firmware's internal target position, rate-limited to max_velocity.
        # It is lazily initialized on the first compute_control() call so that it
        # adopts the type and shape of the state it is fed (float, numpy array or
        # torch tensor), and does not require a log to be loaded.
        self.q_target_smooth: ArrayLike | None = None

        # Firmware acceleration profile [rad/s^2], None when it is not modelled.
        # Like kp and vin, this is a setting of the servo and not an identified
        # parameter. Entries that are 0 (when evaluated over a batch) disable the
        # profile for those entries only.
        self.profile_acceleration: ArrayLike | None = profile_acceleration

        # Value given to profile_acceleration by a log that does not provide the
        # servo registers (see load_log)
        self.default_profile_acceleration: float | None = profile_acceleration

        # Velocity of the internal target, only used by the acceleration profile
        self.dq_target_smooth: ArrayLike | None = None

        # Environments whose internal target still has to be re-seeded, see reset()
        self._to_reset_env_ids: list = []

    def get_extra_inertia(self) -> float:
        return self.model.armature.value

    def reset(self, env_ids=...) -> None:
        """Reset the firmware's internal (rate-limited) target position.

        That target is a joint position, which is only known when the controller
        runs: the reset is therefore deferred to the next :meth:`compute_control`,
        which re-seeds the selected environments from the position it is given.

        :param env_ids: Environments to reset, ``...`` (default) for all of them.
        """
        if env_ids is ...:
            self.q_target_smooth = None
            self.dq_target_smooth = None
            self._to_reset_env_ids.clear()
        else:
            self._to_reset_env_ids.append(env_ids)

    def get_state(self):
        # Internal target position and velocity, plus the resets that are still
        # pending
        return (
            self.q_target_smooth,
            self.dq_target_smooth,
            list(self._to_reset_env_ids),
        )

    def set_state(self, state) -> None:
        q_target_smooth, dq_target_smooth, to_reset_env_ids = (
            (None, None, []) if state is None else state
        )
        self.q_target_smooth = q_target_smooth
        self.dq_target_smooth = dq_target_smooth
        self._to_reset_env_ids = list(to_reset_env_ids)

    @classmethod
    def register_acceleration(
        cls,
        acceleration: ArrayLike,
        maximum_acceleration: ArrayLike = 254,
        acceleration_multiplier: ArrayLike = 1,
    ) -> ArrayLike:
        """Acceleration of the firmware profile [rad/s^2] from the servo registers.

        One register unit is 100 steps/s^2 (4096 steps per turn). The firmware
        uses ``min(Acceleration, Maximum_Acceleration)`` units, or
        ``Acceleration`` alone if ``Maximum_Acceleration`` is 0. An
        ``Acceleration`` of 0 stands for ``Acceleration_Multiplier *
        Maximum_Acceleration`` units, and the profile is disabled when the
        result is 0.

        The firmware applies ``Maximum_Acceleration`` when ``Acceleration`` is
        written: the values passed here should be those in effect, written in
        that order (85, then 41). Measured on firmware 3.10 at 12 V for
        effective values of 25, 50 and 254 units, and for the disabled case.

        :param acceleration: Value of the Acceleration register (address 41).
        :param maximum_acceleration: Value of the Maximum_Acceleration register
            (address 85).
        :param acceleration_multiplier: Value of the Acceleration_Multiplier
            register (address 86).
        :returns: Acceleration [rad/s^2], 0 where the profile is disabled.
        """
        acceleration = np.asarray(acceleration, dtype=float)
        maximum_acceleration = np.asarray(maximum_acceleration, dtype=float)
        acceleration_multiplier = np.asarray(acceleration_multiplier, dtype=float)
        capped = np.where(
            maximum_acceleration > 0,
            np.minimum(acceleration, maximum_acceleration),
            acceleration,
        )
        units = np.where(
            acceleration == 0, acceleration_multiplier * maximum_acceleration, capped
        )
        result = cls.ACCELERATION_UNIT * units
        return float(result) if result.ndim == 0 else result

    def load_log(self, log: dict):
        """Called when a log is loaded.

        On top of kp and vin, reads the firmware acceleration profile from the
        log when it provides both the ``acceleration`` and
        ``maximum_acceleration`` register values (addresses 41 and 85, and
        optionally ``acceleration_multiplier``, address 86). A log without them
        uses :attr:`default_profile_acceleration` (``None`` unless set: the
        profile is not modelled).
        """
        super().load_log(log)
        if "acceleration" in log and "maximum_acceleration" in log:
            self.profile_acceleration = self.register_acceleration(
                log["acceleration"],
                log["maximum_acceleration"],
                log.get("acceleration_multiplier", 1),
            )
        else:
            self.profile_acceleration = self.default_profile_acceleration

    def initialize(self):
        # Torque constant [Nm/A] or [V/(rad/s)]
        self.model.kt = Parameter(0.784532, 0.05, 2.5)  # docs says 8 kg.cm / A

        self.model.error_gain_ratio = Parameter(1.0, 0.1, 10.0)

        # Motor resistance [Ohm]
        self.model.R = Parameter(2.0, 0.1, 10.0)

        # Motor armature / apparent inertia [kg m^2]
        self.model.armature = Parameter(0.0001, 0.00001, 0.04)

        self.model.q_offset = Parameter(0, -0.2, 0.2)

        self.model.max_velocity = Parameter(
            self.default_max_velocity,
            0.1 * self.default_max_velocity,
            10.0 * self.default_max_velocity,
        )

    def compute_control(
        self, q_target: ArrayLike, q: ArrayLike, dq: ArrayLike, dt: float
    ) -> ArrayLike | None:
        """Compute the voltage command from the rate-limited position error.

        The firmware does not track ``q_target`` directly: it moves an internal
        target towards it at most at ``max_velocity``, and runs its P controller
        on that internal target. This is stateful, so :meth:`compute_control`
        must be called once per timestep, in order.

        When :attr:`profile_acceleration` is set, the internal target also follows the
        firmware acceleration profile: it reaches ``q_target`` in minimum time
        at constant acceleration, braking in time to stop on it, and its
        velocity stays within ``max_velocity``.

        The state is kept in ``self.q_target_smooth`` and is (re)initialized to
        the current position ``q`` on the first call after a :meth:`reset` — the
        way the servo behaves when it powers on. It therefore inherits the type
        and shape of ``q`` and works on any backend (float, numpy array or torch
        tensor, in the latter case vectorized over all environments).

        :param q_target: Target joint angle(s) [rad].
        :param q: Current joint angle(s) [rad].
        :param dq: Current joint velocity(ies) [rad/s] (unused here).
        :param dt: Timestep [s], used by the internal target rate limiter.
        :returns: Voltage [V] sent to the motor.
        """
        q_target_smooth = self.q_target_smooth
        dq_target_smooth = self.dq_target_smooth
        if q_target_smooth is None:
            # First call, or first call after a full reset
            q_target_smooth = q
            dq_target_smooth = None
            self._to_reset_env_ids.clear()
        elif self._to_reset_env_ids:
            # Environments reset since the last call: their internal target has to
            # follow their (teleported) position
            for env_ids in self._to_reset_env_ids:
                q_target_smooth[env_ids] = q[env_ids]
                if dq_target_smooth is not None:
                    dq_target_smooth[env_ids] = 0.0
            self._to_reset_env_ids.clear()

        # Internal target position is clipped using maximum velocity
        max_velocity = self.model.max_velocity.value
        max_step = max_velocity * dt
        q_target_clipped = self.backend.clamp(
            q_target,
            q_target_smooth - max_step,
            q_target_smooth + max_step,
        )

        if self.profile_acceleration is None:
            self.q_target_smooth = q_target_clipped
        elif not np.all(np.asarray(dt) > 0):
            # No time elapsed: nothing moves (max_step is 0, so the clipped target
            # is the internal target itself)
            self.q_target_smooth = q_target_clipped
            self.dq_target_smooth = dq_target_smooth
        else:
            # Firmware acceleration profile. Entries with a zero acceleration
            # have the profile disabled: they keep the clipped target above (and
            # are given a dummy acceleration of 1 to keep the math finite).
            enabled = (self.profile_acceleration > 0) * 1.0
            acceleration = self.profile_acceleration * enabled + (1.0 - enabled)
            if dq_target_smooth is None:
                dq_target_smooth = q_target_smooth * 0.0

            # Minimum-time approach in discrete time. Distances are counted in
            # position steps (acceleration * dt^2) and velocities in velocity
            # steps (acceleration * dt). Braking by one velocity step per
            # timestep from n velocity steps travels n (n + 1) / 2 position
            # steps: n is the largest such number of full braking steps that
            # fits in the remaining distance, and the velocity is the one that
            # lands exactly on q_target after n + 1 timesteps.
            error = q_target - q_target_smooth
            velocity_step = acceleration * dt
            distance = abs(error) / (velocity_step * dt)
            n = (0.25 + 2.0 * distance) ** 0.5 - 0.5
            n = n - n % 1.0
            speed = (distance / (n + 1.0) + n / 2.0) * velocity_step
            dq_wanted = self.backend.clamp(
                self.backend.sign(error) * speed, -max_velocity, max_velocity
            )
            dq_target_smooth = dq_target_smooth + self.backend.clamp(
                dq_wanted - dq_target_smooth, -velocity_step, velocity_step
            )
            q_target_profile = q_target_smooth + dq_target_smooth * dt

            self.dq_target_smooth = dq_target_smooth * enabled
            self.q_target_smooth = q_target_profile * enabled + q_target_clipped * (
                1.0 - enabled
            )

        duty_cycle = (
            (self.q_target_smooth - q)
            * self.kp
            * self.error_gain
            * self.model.error_gain_ratio.value
        )
        duty_cycle = self.backend.clamp(duty_cycle, -self.max_pwm, self.max_pwm)
        self.duty_cycle = duty_cycle  # for logging (and the battery drop model)

        return self.vin * duty_cycle
