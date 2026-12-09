"""Command-line tools, on a tiny set of synthetic logs:
bam.process → bam.fit → bam.mae."""

import json
import subprocess
import sys

import numpy as np
import pytest

from conftest import make_log


def run(*args, cwd):
    result = subprocess.run(
        [sys.executable, "-m", *args], cwd=cwd, capture_output=True, text=True
    )
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout


@pytest.fixture
def raw_logs(tmp_path):
    """Raw logs, as recorded: irregular timestamps and no dt."""
    raw = tmp_path / "raw"
    raw.mkdir()
    rng = np.random.default_rng(0)
    for i, (trajectory, kp) in enumerate(
        [("sin_sin", 8), ("up_and_down", 16), ("lift_and_drop", 8), ("sin_sin", 32)]
    ):
        log = make_log(trajectory, 1.0, 0.2, 0.01, 0.15, kp=kp, dt=0.004)
        del log["dt"]
        log["motor"] = "test"
        for entry in log["entries"]:
            entry["timestamp"] += rng.uniform(0, 0.001)
        json.dump(log, open(raw / f"{i}.json", "w"))
    return raw


def test_process(tmp_path, raw_logs):
    processed = tmp_path / "processed"
    processed.mkdir()
    run("bam.process", "--raw", str(raw_logs), "--logdir", str(processed), cwd=tmp_path)
    files = sorted(processed.glob("*.json"))
    assert len(files) == 4
    log = json.load(open(files[0]))
    assert log["dt"] == 0.005
    times = [e["timestamp"] for e in log["entries"]]
    np.testing.assert_allclose(np.diff(times), 0.005)


@pytest.mark.xfail(
    strict=True,
    reason="bam.fit only saves the best parameters every 0.2 s while running, "
    "never at the end, so a short fit writes an empty file",
)
def test_fit_then_mae(tmp_path, raw_logs):
    pytest.importorskip("optuna")
    pytest.importorskip("wandb")
    pytest.importorskip("matplotlib")
    processed = tmp_path / "processed"
    processed.mkdir()
    run("bam.process", "--raw", str(raw_logs), "--logdir", str(processed), cwd=tmp_path)

    params = tmp_path / "params.json"
    run(
        "bam.fit",
        "--logdir", str(processed),
        "--actuator", "sts3215_12v",
        "--model", "m1",
        "--trials", "10",
        "--validation_kp", "32",
        "--output", str(params),
        cwd=tmp_path,
    )  # fmt: skip
    data = json.load(open(params))
    assert data["model"] == "m1"
    assert data["actuator"] == "sts3215_12v"
    assert "friction_base" in data

    results = tmp_path / "mae.json"
    run(
        "bam.mae",
        "--params", str(params),
        "--logdir", str(processed),
        "--json", str(results),
        cwd=tmp_path,
    )  # fmt: skip
    mae = json.load(open(results))
    assert len(mae["params"]["per_log"]) == 4
    assert np.isfinite(mae["params"]["mean"])
