# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

from .testbench import Pendulum
from .erob.actuator import ErobActuator
from .dynamixel.actuator import (
    MXActuator,
    XL320Actuator,
    XL330Actuator,
    XL330CurrentActuator,
)
from .feetech.actuator import STS3215Actuator
from .mangdang.actuator import MD300Actuator
from .unitree.actuator import J288Actuator, J288Pendulum, UnitreeGo1Actuator
from .waveshare.actuator import ST3025Actuator

actuators = {
    # Dynamixel MX series
    "mx64": lambda: MXActuator(Pendulum),
    "mx106": lambda: MXActuator(Pendulum),
    # Dynamixel XL series
    "xl320": lambda: XL320Actuator(Pendulum),
    "xl330": lambda: XL330Actuator(Pendulum),
    "xl330i": lambda: XL330CurrentActuator(Pendulum),
    # eRob actuators with custom PD controller
    "erob80_100": lambda: ErobActuator(Pendulum, damping=2.0),
    "erob80_50": lambda: ErobActuator(Pendulum, damping=1.0),
    # Feetech STS3215
    "sts3215": lambda: STS3215Actuator(Pendulum),
    "sts3215_12v": lambda: STS3215Actuator(Pendulum, vin=12.0),
    # Waveshare ST3025
    "waveshare_st3025": lambda: ST3025Actuator(Pendulum),
    # MangDang MD-300-150 (outputs id_1, id_2 and id_3)
    "mangdang_md300_id_1": lambda: MD300Actuator(Pendulum),
    "mangdang_md300_id_2": lambda: MD300Actuator(Pendulum),
    "mangdang_md300_id_3": lambda: MD300Actuator(Pendulum),
    # Unitree Go1
    "unitree_go1": lambda: UnitreeGo1Actuator(Pendulum),
    # Unitree J288 digital servo
    "unitree_j288": lambda: J288Actuator(J288Pendulum),
}
