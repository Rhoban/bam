# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

# from bam.feetech.feetech_pwm_control import FeetechPWMControl
try:
    from pypot.feetech import FeetechSTS3215IO
except ImportError:
    raise SystemExit(
        "bam.feetech.record needs the support-feetech-sts3215 branch of pypot:\n"
        '    pip install "pypot @ git+https://github.com/pollen-robotics/pypot'
        '@support-feetech-sts3215"'
    )
import rustypot
import json
import datetime
import os
import numpy as np
import argparse
import time
from bam.trajectory import *

arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--mass", type=float, required=True)
arg_parser.add_argument("--length", type=float, required=True)
arg_parser.add_argument("--arm_mass", type=float, default=0.0)
arg_parser.add_argument("--port", type=str, default="/dev/ttyACM0")
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--trajectory", type=str, default="lift_and_drop")
arg_parser.add_argument("--motor", type=str, required=True)
arg_parser.add_argument("--kp", type=int, default=32)
arg_parser.add_argument("--vin", type=float, required=True, help="Supply voltage [V], written to the log: the model uses it")
arg_parser.add_argument("--id", type=int, required=True)
args = arg_parser.parse_args()

os.makedirs(args.logdir, exist_ok=True)

if args.trajectory not in trajectories:
    raise ValueError(f"Unknown trajectory: {args.trajectory}")

# motors = {
#     "test": (1, "sts3215"),
# }
ids = [args.id]

# motor = FeetechPWMControl(id=args.id)
io = FeetechSTS3215IO(args.port)
io.set_mode({args.id: 0})
# control = rustypot.feetech("/dev/ttyACM0", 1000000)
# control.set_mode(ids, 0)

trajectory = trajectories[args.trajectory]

start = time.time()
while time.time() - start < 1.0:
    goal_position, torque_enable = trajectory(0)
    if torque_enable:
        io.set_goal_position({args.id: np.rad2deg(goal_position)})
        # control.write_goal_position(ids, [goal_position])
        io.enable_torque(ids)
        # control.enable_torque(ids)
        # motor.goal_position = np.rad2deg(goal_position)
        # motor.enable_torque()
    else:
        io.disable_torque(ids)
        # control.disable_torque(ids)
        # motor.disable_torque()
    # control.set_kps(ids, [32])
    io.set_P_coefficient({args.id: args.kp})
    io.set_D_coefficient({args.id: 0})

    # motor.kp = args.kp


# Registers of the firmware acceleration profile (addresses 41 and 85), as they
# are during the recording: they are stored in the log
acceleration = int(io.get_acceleration(ids)[0])
maximum_acceleration = int(io.get_maximum_acceleration(ids)[0])

start = time.time()
data = {
    "mass": args.mass,
    "arm_mass": args.arm_mass,
    "length": args.length,
    "kp": args.kp,
    "vin": args.vin,
    "acceleration": acceleration,
    "maximum_acceleration": maximum_acceleration,
    "motor": args.motor,
    "trajectory": args.trajectory,
    "entries": [],
}


def read_data():
    # position = control.read_present_position(ids)[0]
    position = np.deg2rad(io.get_present_position(ids)[0])
    # position = np.deg2rad(motor.io.get_present_position([motor.id])[0])

    # speed = np.deg2rad(motor.io.get_present_speed([motor.id])[0])  # TODO convert
    # speed = motor.get_present_speed()
    # speed = control.read_present_velocity(ids)[0]
    speed = np.deg2rad(io.get_present_speed(ids)[0])

    load = 0  # TMP

    volts = io.get_present_voltage(ids)[0] * 0.1
    # volts = 0

    # temp = motor.io.get_present_temperature([motor.id])[0]
    temp = 0

    return {
        "position": float(position),
        "speed": float(speed),
        "load": float(load),
        "input_volts": float(volts),
        "temp": float(temp),
    }


while time.time() - start < trajectory.duration:
    t = time.time() - start
    goal_position, new_torque_enable = trajectory(t)
    if new_torque_enable != torque_enable:
        if new_torque_enable:
            # control.enable_torque(ids)
            # motor.enable_torque()
            io.enable_torque(ids)
        else:
            # control.disable_torque(ids)
            io.disable_torque(ids)
            # motor.disable_torque()
        torque_enable = new_torque_enable
        time.sleep(0.001)
    if torque_enable:
        # control.write_goal_position(ids, [goal_position])
        io.set_goal_position({args.id: np.rad2deg(goal_position)})

        # motor.goal_position = np.rad2deg(goal_position)
        time.sleep(0.001)

    t0 = time.time() - start
    entry = read_data()

    t1 = time.time() - start

    entry["timestamp"] = (t0 + t1) / 2.0
    entry["goal_position"] = goal_position
    entry["torque_enable"] = torque_enable
    data["entries"].append(entry)

goal_position = data["entries"][-1]["position"]
return_dt = 0.01
max_variation = return_dt * 1.0
while abs(goal_position) > 0:
    if goal_position > 0:
        goal_position = max(0, goal_position - max_variation)
    else:
        goal_position = min(0, goal_position + max_variation)

    # control.write_goal_position(ids, [goal_position])
    # motor.goal_position = np.rad2deg(goal_position)
    io.set_goal_position({args.id: np.rad2deg(goal_position)})

    time.sleep(return_dt)

# control.write_goal_position(ids, [0])
io.set_goal_position({args.id: 0})
# motor.goal_position = 0
time.sleep(1)

# control.disable_torque(ids)
io.disable_torque(ids)
# motor.disable_torque()


# Format YYYY-MM-DD_HH:mm:ss"
date = datetime.datetime.now().strftime("%Y-%m-%d_%Hh%Mm%S")

filename = f"{args.logdir}/{date}.json"

json.dump(data, open(filename, "w"))
