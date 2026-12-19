"""Shared helpers for the BAM test suite.

The tests never need recorded data: logs are synthesized from BAM's own
trajectories (:mod:`bam.trajectory`), on a pendulum sized for each actuator.
"""

from pathlib import Path

import numpy as np
import pytest

import bam
from bam.trajectory import trajectories

PARAMS_ROOT = Path(bam.__file__).parent / "params"
GOLDEN_DIR = Path(__file__).parent / "golden"

#: Every bundled parameter file, as a path relative to bam/params
BUNDLED_PARAMS = sorted(
    p.relative_to(PARAMS_ROOT).as_posix() for p in PARAMS_ROOT.glob("*/*.json")
)

#: Pendulum and firmware settings used to synthesize logs for each bundled
#: actuator folder. They are in the range each actuator was identified on.
SETUPS = {
    "erob80_100": dict(mass=5.0, arm_mass=0.5, length=0.5, kp=25.0),
    "erob80_50": dict(mass=5.0, arm_mass=0.5, length=0.5, kp=25.0),
    "feetech_sts3215_12V": dict(mass=0.2, arm_mass=0.01, length=0.15, kp=8.0),
    "feetech_sts3215_7_4V": dict(mass=0.2, arm_mass=0.01, length=0.15, kp=16.0),
    "mangdang_md300_id_1": dict(mass=0.061, arm_mass=0.016, length=0.12, kp=120.0),
    "mangdang_md300_id_2": dict(mass=0.061, arm_mass=0.016, length=0.12, kp=120.0),
    "mangdang_md300_id_3": dict(mass=0.061, arm_mass=0.016, length=0.12, kp=120.0),
    "mx106": dict(mass=0.5, arm_mass=0.05, length=0.15, kp=32.0),
    "mx64": dict(mass=0.5, arm_mass=0.05, length=0.15, kp=32.0),
    # The J288 firmware also has a damping gain (kd)
    "unitree_j288": dict(mass=0.4, arm_mass=0.017, length=0.15, kp=2.01, kd=0.05),
    "waveshare_st3025": dict(mass=0.2, arm_mass=0.01, length=0.15, kp=16.0),
    "xl320": dict(mass=0.1, arm_mass=0.01, length=0.1, kp=8.0),
    "xl330": dict(mass=0.1, arm_mass=0.01, length=0.1, kp=400.0),
}

#: Trajectories used for the synthetic logs, and how long they are played [s]
GOLDEN_TRAJECTORIES = {
    "sin_time_square": 3.0,
    "lift_and_drop": 3.0,
    "up_and_down": 3.0,
}

DT = 0.005


def make_log(
    trajectory: str,
    duration: float,
    mass: float,
    arm_mass: float,
    length: float,
    kp: float,
    vin: float | None = None,
    dt: float = DT,
    kd: float | None = None,
) -> dict:
    """Build a processed log (as written by ``bam.process``) whose goal follows
    one of BAM's trajectories. The recorded position is the goal itself, which
    is enough for rollouts (only the first entry sets the initial state)."""
    entries = []
    for t in np.arange(0.0, duration, dt):
        goal, enable = trajectories[trajectory](t)
        entries.append(
            {
                "timestamp": float(t),
                "goal_position": float(goal),
                "position": float(goal),
                "speed": 0.0,
                "torque_enable": bool(enable),
            }
        )
    log = {
        "mass": mass,
        "arm_mass": arm_mass,
        "length": length,
        "kp": kp,
        "dt": dt,
        "trajectory": trajectory,
        "entries": entries,
    }
    if vin is not None:
        log["vin"] = vin
    if kd is not None:
        log["kd"] = kd
    return log


def setup_for(params: str) -> dict:
    """Pendulum and firmware settings for a bundled parameter file."""
    return SETUPS[params.split("/")[0]]


def golden_logs(params: str) -> dict:
    """The synthetic logs a bundled parameter file is rolled out on."""
    return {
        name: make_log(name, duration, **setup_for(params))
        for name, duration in GOLDEN_TRAJECTORIES.items()
    }


@pytest.fixture
def params_path():
    """Absolute path of a bundled parameter file."""

    def _path(rel: str) -> str:
        return str(PARAMS_ROOT / rel)

    return _path


#: Every bundled motor (folder of bam/params). The tests that depend on the
#: motor run on all of them.
MOTORS = sorted(SETUPS)

#: The voltage-controlled DC motors, which the generic mjlab actuator supports.
#: Not the eRob current drives, and not the J288: its firmware controls the
#: motor torque (the supply voltage only bounds it), and its commands (damping
#: gain, speed and torque targets) need bam.unitree.mjlab.J288BamActuator
DC_MOTORS = [
    m for m in MOTORS if not m.startswith("erob") and m != "unitree_j288"
]


def motor_log(motor: str, trajectory: str, duration: float, **overrides) -> dict:
    """A synthetic log on the pendulum and firmware gain set up for a motor."""
    return make_log(trajectory, duration, **{**SETUPS[motor], **overrides})


def motor_model(motor: str, model: str = "m6"):
    """A bundled model, with the firmware gain set up for the motor."""
    from bam.model import load_model

    m = load_model(motor_name=motor, model=model)
    m.actuator.kp = SETUPS[motor]["kp"]
    if "kd" in SETUPS[motor]:
        m.actuator.kd = SETUPS[motor]["kd"]
    return m


def subprocess_env(**extra) -> dict:
    """Environment for the command-line tools run by the tests.

    mjlab sets MUJOCO_GL=egl when it is imported (by tests/test_mjlab.py): the
    tools would inherit it, and MuJoCo would then need an EGL library.
    """
    import os

    env = {k: v for k, v in os.environ.items() if k != "MUJOCO_GL"}
    env.update(extra)
    return env
