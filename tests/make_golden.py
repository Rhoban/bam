"""Regenerate the golden rollouts that tests/test_golden.py compares against.

Every bundled parameter file is rolled out with the reference simulator on the
synthetic logs of tests/conftest.py, and the positions are saved to
tests/golden/rollouts.npz.

Only run this when a change of behaviour is intended, and say so in the pull
request, with the size of the change (``pytest tests/test_golden.py`` prints it
before the files are regenerated)::

    python tests/make_golden.py
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))

from conftest import BUNDLED_PARAMS, GOLDEN_DIR, PARAMS_ROOT, golden_logs  # noqa: E402

from bam import simulate  # noqa: E402
from bam.model import load_model  # noqa: E402


def rollout(params: str, log: dict) -> np.ndarray:
    model = load_model(str(PARAMS_ROOT / params))
    positions, _, _ = simulate.Simulator(model).rollout_log(log, simulate_control=True)
    return np.array([float(np.asarray(p).ravel()[0]) for p in positions])


def golden_key(params: str, trajectory: str) -> str:
    return f"{params}|{trajectory}"


def compute_all() -> dict:
    out = {}
    for params in BUNDLED_PARAMS:
        for trajectory, log in golden_logs(params).items():
            out[golden_key(params, trajectory)] = rollout(params, log)
    return out


if __name__ == "__main__":
    GOLDEN_DIR.mkdir(exist_ok=True)
    rollouts = compute_all()
    np.savez_compressed(GOLDEN_DIR / "rollouts.npz", **rollouts)
    print(f"Wrote {len(rollouts)} rollouts to {GOLDEN_DIR / 'rollouts.npz'}")
