#!/usr/bin/env python3
# Copyright 2025 Marc Duclusaud & Grégoire Passault
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:
#
#     http://www.apache.org/licenses/LICENSE-2.0

"""Compare BAM models by mean absolute error (MAE) on a log directory.

Example::

    uv run python mae.py --params params/xl330/ --logdir data_processed/
    uv run python mae.py --params params/xl330/m4.json params/xl330/m6.json \
        --logdir data_processed/
"""

import argparse
import json
from pathlib import Path

import numpy as np

from bam.logs import Logs
from bam.model import load_model
from bam import simulate

arg_parser = argparse.ArgumentParser(description="Compare BAM model MAEs")
arg_parser.add_argument(
    "--params",
    type=str,
    required=True,
    nargs="+",
    help="Directories containing *.json param files, and/or param files themselves",
)
arg_parser.add_argument(
    "--logdir", type=str, required=True, help="Directory containing log files"
)
arg_parser.add_argument(
    "--reset_period",
    type=float,
    default=None,
    help="Reset period for simulation rollouts (s)",
)
arg_parser.add_argument(
    "--sort",
    action="store_true",
    default=False,
    help="Sort bars by MAE (default: keep evaluation order)",
)
arg_parser.add_argument("--no-sort", dest="sort", action="store_false")
arg_parser.add_argument(
    "--json",
    type=str,
    default=None,
    help="Write results to this JSON file instead of plotting",
)
arg_parser.add_argument(
    "--mujoco",
    action="store_true",
    help="Use the MuJoCo (CPU) simulator backend instead of the reference one",
)
arg_parser.add_argument(
    "--mjlab",
    action="store_true",
    help="Use the mjlab (MuJoCo Warp / GPU) simulator backend, vectorized over all logs",
)
args = arg_parser.parse_args()

if args.mujoco:
    # Imported lazily so the default (reference) backend doesn't require MuJoCo.
    from bam import mujoco as mujoco_backend

if args.mjlab:
    # Imported lazily so other backends don't require mjlab.
    from bam import mjlab as mjlab_backend

# ── Load logs ─────────────────────────────────────────────────────────────────
logs = Logs(args.logdir)
print(f"Loaded {len(logs.logs)} logs from {args.logdir}")

# ── Discover param files ──────────────────────────────────────────────────────
# Each --params entry is either a directory of *.json files, or a param file.
param_files = []
for params in args.params:
    params_path = Path(params)
    if params_path.is_dir():
        found = sorted(params_path.glob("*.json"))
        if not found:
            raise FileNotFoundError(f"No *.json files found in {params_path}")
        param_files += found
    elif params_path.is_file():
        param_files.append(params_path)
    else:
        raise FileNotFoundError(f"No such file or directory: {params_path}")
print(f"Found {len(param_files)} param files: {[p.name for p in param_files]}")

# Labels are the file stems (m4, m6, ...), unless two param files share the same
# stem, in which case the paths are used to tell them apart.
param_labels = [param_file.stem for param_file in param_files]
if len(set(param_labels)) != len(param_labels):
    param_labels = [str(param_file) for param_file in param_files]


# ── MAE computation ───────────────────────────────────────────────────────────
def _mae(positions, log: dict) -> float:
    log_positions = np.array([entry["position"] for entry in log["entries"]])
    return float(np.mean(np.abs(np.array(positions) - log_positions)))


def compute_mae(model, log: dict) -> float:
    if args.mujoco:
        simulator = mujoco_backend.Simulator(model, command_delay=True)
        positions, _, _ = simulator.rollout_log(log, reset_period=args.reset_period)
    else:
        simulator = simulate.Simulator(model)
        positions, _, _ = simulator.rollout_log(
            log, reset_period=args.reset_period, simulate_control=True
        )
    return _mae(positions, log)


def compute_maes_mjlab(param_file, all_logs: list) -> list:
    """Vectorized MAEs for one param file over all logs, using the mjlab GPU backend.

    Logs are grouped by ``dt`` (a batch must share a single MuJoCo timestep) and
    each group is rolled out in a single parallel ``rollout_logs`` call.
    """
    simulator = mjlab_backend.Simulator(json_path=str(param_file), command_delay=True)
    groups: dict[float, list[int]] = {}
    for i, log in enumerate(all_logs):
        groups.setdefault(log["dt"], []).append(i)

    maes: list[float | None] = [None] * len(all_logs)
    for indices in groups.values():
        batch = [all_logs[i] for i in indices]
        positions, _, _ = simulator.rollout_logs(batch, reset_period=args.reset_period)
        for j, i in enumerate(indices):
            maes[i] = _mae(positions[j], all_logs[i])
    return maes


results = {}  # name → list of per-log MAEs

for param_file, label in zip(param_files, param_labels):
    try:
        model = load_model(str(param_file))
    except Exception as e:
        print(f"  {'[SKIP] ' + label:30s} ({e})")
        continue
    print(f"  {label:30s}", end="", flush=True)

    if args.mjlab:
        maes = compute_maes_mjlab(param_file, logs.logs)
    else:
        maes = [compute_mae(model, log) for log in logs.logs]

    mean_mae = float(np.mean(maes))
    std_mae = float(np.std(maes))
    results[label] = {"mean": mean_mae, "std": std_mae, "per_log": maes}
    print(f"MAE = {mean_mae * 1000:.2f} ± {std_mae * 1000:.2f} mrad")


# ── JSON output ───────────────────────────────────────────────────────────────
if args.json is not None:
    with open(args.json, "w") as f:
        json.dump(results, f, indent=2)
    print(f"Wrote results for {len(results)} models to {args.json}")
    raise SystemExit(0)


# ── Box plot ──────────────────────────────────────────────────────────────────
# Imported here, so that --json does not require matplotlib
import matplotlib.pyplot as plt  # noqa: E402

labels = list(results.keys())
per_log = [np.array(results[k]["per_log"]) * 1000 for k in labels]  # → mrad
means = np.array([results[k]["mean"] for k in labels]) * 1000
medians = np.array([np.median(d) for d in per_log])

if args.sort:
    order = np.argsort(means)
    labels = [labels[i] for i in order]
    per_log = [per_log[i] for i in order]
    means = means[order]
    medians = medians[order]

fig, ax = plt.subplots(figsize=(max(6, len(labels) * 0.9 + 1), 5))
positions = np.arange(1, len(labels) + 1)
bp = ax.boxplot(
    per_log,
    positions=positions,
    widths=0.6,
    showmeans=True,
    meanline=True,
    patch_artist=True,
    medianprops=dict(color="black"),
    meanprops=dict(color="firebrick", linestyle="--"),
)
for patch in bp["boxes"]:
    patch.set_facecolor("steelblue")
    patch.set_alpha(0.6)
    patch.set_edgecolor("black")
    patch.set_linewidth(0.7)

# Custom annotation: median MAE next to each box, at the median line's level.
for pos, median in zip(positions, medians):
    ax.text(
        pos + 0.35,
        median,
        f"{median:.1f}",
        ha="left",
        va="center",
        fontsize=8,
        color="black",
    )

ax.set_xticks(positions, labels)
ax.set_ylabel("MAE [mrad]")
ax.set_xlabel("Model")
ax.set_title(f"Model comparison — {len(logs.logs)} logs from {Path(args.logdir).name}")
ax.grid(axis="y", linestyle="--", alpha=0.5)
plt.tight_layout()
plt.show()
