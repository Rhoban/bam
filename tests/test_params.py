"""Checks on the bundled parameter files (bam/params)."""

import json

import pytest

from bam.actuators import actuators
from bam.model import load_model, models

from conftest import BUNDLED_PARAMS, PARAMS_ROOT, SETUPS

FOLDERS = sorted({p.split("/")[0] for p in BUNDLED_PARAMS})


def test_there_are_bundled_params():
    assert len(BUNDLED_PARAMS) >= 54


@pytest.mark.parametrize("folder", FOLDERS)
def test_folder_has_m1_to_m6(folder):
    names = sorted(p.name for p in (PARAMS_ROOT / folder).glob("*.json"))
    assert names == [f"m{i}.json" for i in range(1, 7)]


@pytest.mark.parametrize("folder", FOLDERS)
def test_folder_has_a_test_setup(folder):
    # A new actuator folder needs a pendulum setup in tests/conftest.py, so that
    # it is covered by the golden rollouts
    assert folder in SETUPS


@pytest.mark.parametrize("folder", FOLDERS)
def test_folder_uses_a_single_actuator(folder):
    names = {
        json.load(open(p))["actuator"] for p in (PARAMS_ROOT / folder).glob("*.json")
    }
    assert len(names) == 1


@pytest.mark.parametrize("params", BUNDLED_PARAMS)
def test_params_file_is_consistent(params):
    data = json.load(open(PARAMS_ROOT / params))

    # The model and actuator are known, and the file name matches the model
    assert data["model"] in models
    assert data["actuator"] in actuators
    assert params.endswith(f"/{data['model']}.json")

    # Every value in the file is a parameter of that model: an unknown key would
    # be silently ignored when loading
    model = load_model(str(PARAMS_ROOT / params))
    parameters = model.get_parameters()
    unknown = set(data) - set(parameters) - {"model", "actuator"}
    assert not unknown, f"unknown keys: {sorted(unknown)}"

    # And it is loaded as is
    for name, value in data.items():
        if name in parameters:
            assert parameters[name].value == value


def test_load_model_by_name():
    model = load_model(motor_name="xl330", model="m6")
    assert model.name == "m6"
    assert model.actuator_name == "xl330"


def test_load_model_unknown_name():
    with pytest.raises(FileNotFoundError):
        load_model(motor_name="xl330", model="m7")
    with pytest.raises(ValueError):
        load_model(motor_name="xl330")
