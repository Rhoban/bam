"""Non-regression: the bundled models must keep simulating exactly as before.

The reference rollouts are in tests/golden/rollouts.npz (see make_golden.py).
A failure here means that a change modifies how an identified model behaves in
simulation. If that is intended, regenerate the golden file and explain the
change in the pull request.
"""

import numpy as np
import pytest

from conftest import BUNDLED_PARAMS, GOLDEN_DIR, GOLDEN_TRAJECTORIES, golden_logs
from make_golden import golden_key, rollout

#: Allowed difference with the golden rollouts [rad]. Rollouts are deterministic,
#: this only absorbs floating-point differences between numpy builds.
TOLERANCE = 1e-9


@pytest.fixture(scope="module")
def golden():
    with np.load(GOLDEN_DIR / "rollouts.npz") as data:
        return {key: data[key] for key in data.files}


def test_golden_covers_every_bundled_model(golden):
    expected = {
        golden_key(p, t) for p in BUNDLED_PARAMS for t in GOLDEN_TRAJECTORIES
    }
    assert set(golden) == expected


@pytest.mark.parametrize("params", BUNDLED_PARAMS)
def test_rollouts_match_golden(params, golden):
    for trajectory, log in golden_logs(params).items():
        positions = rollout(params, log)
        reference = golden[golden_key(params, trajectory)]
        assert positions.shape == reference.shape
        error = np.max(np.abs(positions - reference))
        assert error <= TOLERANCE, (
            f"{params} on {trajectory}: max difference {error * 1000:.6f} mrad "
            f"with the golden rollout"
        )
