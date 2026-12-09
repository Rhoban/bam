"""Friction models m1 to m6 (bam.model)."""

import numpy as np
import pytest

from bam.actuators import actuators
from bam.model import models


def make(name: str, actuator: str = "mx64"):
    model = models[name]()
    model.set_actuator(actuators[actuator]())
    # Non-zero values for every friction parameter
    for k, parameter in enumerate(model.get_parameters().values()):
        parameter.value = parameter.min + (0.3 + 0.05 * k % 0.5) * (
            parameter.max - parameter.min
        )
    return model


@pytest.mark.parametrize("name", list(models))
def test_friction_budget_is_positive(name):
    model = make(name)
    rng = np.random.default_rng(0)
    for _ in range(200):
        tm, te, dq = rng.normal(scale=[2.0, 2.0, 3.0])
        frictionloss, damping = model.compute_frictions(tm, te, dq)
        assert frictionloss >= 0.0
        assert damping >= 0.0


@pytest.mark.parametrize("name", list(models))
def test_friction_budget_vectorizes(name):
    # Batched evaluation (as in bam.fit) gives the same values as one by one
    model = make(name)
    rng = np.random.default_rng(1)
    tm, te, dq = rng.normal(scale=2.0, size=(3, 50))
    batch, _ = model.compute_frictions(tm, te, dq)
    single = [model.compute_frictions(a, b, c)[0] for a, b, c in zip(tm, te, dq)]
    np.testing.assert_allclose(batch, single, rtol=1e-12)


def test_m1_is_coulomb_viscous():
    model = make("m1")
    frictionloss, damping = model.compute_frictions(1.0, -0.5, 2.0)
    assert frictionloss == model.friction_base.value
    assert damping == model.friction_viscous.value


@pytest.mark.parametrize("name", ["m2", "m4", "m5", "m6"])
def test_stribeck_vanishes_with_speed(name):
    model = make(name)
    at_rest, _ = model.compute_frictions(0.3, 0.2, 0.0)
    fast, _ = model.compute_frictions(0.3, 0.2, 100.0)
    assert at_rest > fast


@pytest.mark.parametrize("name", ["m3", "m4", "m5", "m6"])
def test_load_dependent_friction_grows_with_load(name):
    model = make(name)
    low, _ = model.compute_frictions(0.1, -0.1, 1.0)
    high, _ = model.compute_frictions(1.0, -1.0, 1.0)
    assert high > low


def test_parameters_and_values():
    model = make("m6")
    parameters = model.get_parameters()
    for name in ("kt", "R", "q_offset", "command_delay", "friction_base", "alpha"):
        assert name in parameters
    parameters["kt"].optimize = False
    assert "kt" not in model.get_parameter_values()


def test_load_parameters_from_dict():
    model = make("m1")
    model.load_parameters_from_dict({"friction_base": 0.123, "unknown": 1.0})
    assert model.friction_base.value == 0.123


def test_actuator_can_declare_q_offset_bounds():
    # The STS3215 declares q_offset in [-0.2, 0.2]
    model = models["m1"]()
    model.set_actuator(actuators["sts3215"]())
    assert (model.q_offset.min, model.q_offset.max) == (-0.2, 0.2)


def test_m6_quadratic_term_only_when_torques_oppose():
    # As documented in docs/theory/models.rst: Q applies only when the motor and
    # external torques have opposite signs
    model = make("m6")
    with_quad = model.compute_frictions(1.0, -0.5, 0.0)[0]
    model.load_friction_external_quad.value = 0.0
    model.load_friction_motor_quad.value = 0.0
    without_quad = model.compute_frictions(1.0, -0.5, 0.0)[0]
    assert with_quad > without_quad

    model = make("m6")
    same_sign = model.compute_frictions(1.0, 0.5, 0.0)[0]
    model.load_friction_external_quad.value = 0.0
    model.load_friction_motor_quad.value = 0.0
    assert model.compute_frictions(1.0, 0.5, 0.0)[0] == same_sign
