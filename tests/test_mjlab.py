"""mjlab (MuJoCo Warp) backend. Skipped where mjlab is not installed (it needs
torch and MuJoCo Warp); run it on a machine with the mjlab extra."""

import types

import numpy as np
import pytest

pytest.importorskip("mjlab")
torch = pytest.importorskip("torch")

from bam.mjlab import BamActuator  # noqa: E402
from bam.model import load_model  # noqa: E402

from conftest import BUNDLED_PARAMS, PARAMS_ROOT  # noqa: E402

DC_MOTOR_PARAMS = [p for p in BUNDLED_PARAMS if not p.startswith("erob")]


@pytest.mark.parametrize("params", DC_MOTOR_PARAMS)
def test_friction_budget_matches_the_model(params):
    # The vectorized friction budget of BamActuator is the one of
    # bam.model.Model.compute_frictions
    model = load_model(str(PARAMS_ROOT / params))
    actuator = types.SimpleNamespace(_bam_model=model, friction_scale=None)

    rng = np.random.default_rng(0)
    motor, external, dq = rng.normal(scale=[[1.0], [1.0], [2.0]], size=(3, 500))
    if model.stribeck:
        stribeck = np.exp(
            -(np.abs(dq / model.dtheta_stribeck.value) ** model.alpha.value)
        )
    else:
        stribeck = np.zeros_like(dq)

    t = lambda x: torch.as_tensor(x, dtype=torch.float64)  # noqa: E731
    budget = BamActuator._compute_friction_budget(
        actuator, t(motor), t(external), t(stribeck)
    )
    expected, _ = model.compute_frictions(motor, external, dq)
    np.testing.assert_allclose(budget.numpy(), expected, rtol=1e-12, atol=1e-12)
