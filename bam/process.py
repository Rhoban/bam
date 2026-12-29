# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import glob
from copy import deepcopy
import os
import json
import numpy as np
import argparse

from bam import message

# The first sample of a recording comes a few milliseconds after its start, and
# the values at t = 0 are extrapolated from the first two samples. Beyond this
# delay [s], the extrapolation would be meaningless.
MAX_START_DELAY = 0.02

arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--raw", type=str, required=True)
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--dt", type=float, default=0.005)
args = arg_parser.parse_args()

for logfile in glob.glob(f"{args.raw}/*.json"):
    data = json.load(open(logfile))
    data_output = deepcopy(data)
    data_output["entries"] = []
    data_output["dt"] = args.dt

    duration = data["entries"][-1]["timestamp"]
    print(f"* Processing {logfile} with duration {duration:.2f}s")
    ts = np.arange(0.0, duration, args.dt)
    start = data["entries"][0]["timestamp"]
    if start > MAX_START_DELAY:
        print(
            message.yellow(
                f"WARNING: the first sample comes after {start:.2f}s, the processed log "
                "starts there. bam.fit shortens all the logs to the shortest one: "
                "consider removing this log, or recording it again"
            )
        )
        ts = ts[ts >= start]
    frame = 0

    for t in ts:
        while t > data["entries"][frame + 1]["timestamp"]:
            frame += 1
        entry_1 = data["entries"][frame]
        entry_2 = data["entries"][frame + 1]
        new_entry = {}

        span = entry_2["timestamp"] - entry_1["timestamp"]
        # Two entries with the same timestamp: take the first one
        ratio = (t - entry_1["timestamp"]) / span if span > 0 else 0.0
        for key in entry_1:
            if key == "timestamp":
                continue
            new_entry[key] = entry_1[key] + (entry_2[key] - entry_1[key]) * ratio

        new_entry["torque_enable"] = (
            True if (new_entry["torque_enable"] > 0.5) else False
        )
        new_entry["timestamp"] = t

        data_output["entries"].append(new_entry)

    filename = os.path.basename(logfile)
    output_filename = f"{args.logdir}/{filename}"
    json.dump(data_output, open(output_filename, "w"))
