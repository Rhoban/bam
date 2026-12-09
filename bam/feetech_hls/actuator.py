# Copyright 2026 BAM Project
# Licensed under the Apache License, Version 2.0 (the "License");

from __future__ import annotations

from bam.actuator import VoltageControlledActuator
from bam.parameter import Parameter
from bam.testbench import Testbench


class FeetechHLSActuator(VoltageControlledActuator):
    """Feetech HLS2915 in firmware Position mode.

    The HLS firmware converts a position error to PWM duty. BAM therefore models
    it as a voltage-controlled actuator: the fitted ``error_gain_ratio`` maps
    the firmware ``kp`` register into duty cycle, then the DC motor equation
    accounts for winding resistance and back-EMF.
    """

    def __init__(self, testbench_class: Testbench):
        super().__init__(
            testbench_class,
            vin=12.0,
            kp=8.0,
            # HLS uses the same 0--255 gain register convention as SMS/STS
            # servos. The fitted ratio absorbs the vendor's undocumented
            # register-to-duty scaling.
            error_gain=0.166,
            max_pwm=1.0,
        )

    def initialize(self):
        # Datasheet stall and no-load specifications both put Kt near 0.97 Nm/A.
        # Position logs only constrain combinations of kt and R (stiffness
        # kt * error_gain_ratio / R, damping kt^2 / R): kt and R are effective
        # values, and R is kept around its bench measurements so that they stay
        # physically meaningful.
        self.model.kt = Parameter(0.97, 0.2, 2.5)

        # Bench measurements: 7.06 and 7.56 ohm, and 8.0 ohm from the datasheet
        # stall current
        self.model.R = Parameter(7.5, 6.0, 9.0)

        # Convert the firmware Kp register to duty. The HLS manual does not
        # specify this scale, so it must be identified from position-mode logs.
        self.model.error_gain_ratio = Parameter(1.0, 0.1, 10.0)

        self.model.armature = Parameter(0.001, 0.00001, 0.006)
        self.model.q_offset = Parameter(0.0, -0.5, 0.5)

    def compute_control(self, q_target, q, dq, dt):
        duty_cycle = (
            (q_target - q)
            * self.kp
            * self.error_gain
            * self.model.error_gain_ratio.value
        )
        duty_cycle = self.backend.clamp(duty_cycle, -self.max_pwm, self.max_pwm)
        self.duty_cycle = duty_cycle
        return self.vin * duty_cycle

    def get_extra_inertia(self) -> float:
        return self.model.armature.value
