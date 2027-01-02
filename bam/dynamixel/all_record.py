# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import argparse
import os
import time


arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--mass", type=float, required=True)
arg_parser.add_argument("--arm-mass", type=float, required=True)
arg_parser.add_argument("--length", type=float, required=True)
arg_parser.add_argument("--motor", type=str, required=True)
arg_parser.add_argument("--port", type=str, default="/dev/ttyUSB0")
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--vin", type=float, required=True, help="Supply voltage [V], written to the log: the model uses it")
arg_parser.add_argument("--speak", action="store_true")
args = arg_parser.parse_args()

# Firmware (P, D) gains
GAINS = {
    "mx64": [(4, 0), (8, 0), (16, 0), (32, 0)],
    "mx106": [(4, 0), (8, 0), (16, 0), (32, 0)],
    "xl320": [(4, 0), (8, 0), (16, 0), (32, 0)],
    "xl330": [(50, 0), (100, 0), (150, 0), (200, 0), (300, 0)],
    # With P only, a step overshoots by 30 to 70 % in current-based position mode.
    # These D gains bring it to about 10 % on a bare horn.
    "xl330i": [(100, 190), (200, 330), (400, 570), (800, 970)],
}

if args.motor not in GAINS:
    raise ValueError(f"Unknown motor '{args.motor}'. Known motors: {list(GAINS.keys())}")

gains = GAINS[args.motor]
trajectories = ["sin_sin", "lift_and_drop", "up_and_down", "sin_time_square"]

command_base = f"uv run -m bam.dynamixel.record --mass {args.mass} --arm-mass {args.arm_mass} --length {args.length}"
command_base += (
    f" --port {args.port} --logdir {args.logdir} --motor {args.motor} --vin {args.vin}"
)


for kp, kd in gains:
    for trajectory in trajectories:
        sentence = f"Kp {kp}{f', Kd {kd}' if kd else ''}, trajectory {trajectory.replace('_', ' ')}"
        print(sentence)

        if args.speak:
            from gtts import gTTS

            myobj = gTTS(text=sentence, lang="en", slow=False)
            myobj.save("/tmp/message.mp3")
            os.system("mpg321 /tmp/message.mp3")

        command = f"{command_base} --kp {kp} --trajectory {trajectory}"
        if kd:
            command += f" --kd {kd}"
        os.system(command)

        if trajectory == "sin_time_square":
            time.sleep(3)
