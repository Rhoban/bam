"""Command-line tools, on a tiny set of synthetic logs:
bam.process → bam.fit → bam.mae."""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from conftest import make_log, subprocess_env


def run(*args, cwd):
    result = subprocess.run(
        [sys.executable, "-m", *args], cwd=cwd, capture_output=True, text=True,
        env=subprocess_env(),
    )  # fmt: skip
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


def test_fit_then_mae(tmp_path, raw_logs):
    # Neither wandb (only used with --wandb) nor matplotlib (only used for the
    # plot, not with --json) is needed
    pytest.importorskip("optuna")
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


def test_process_with_repeated_timestamps(tmp_path):
    raw = tmp_path / "raw"
    raw.mkdir()
    log = make_log("sin_sin", 0.5, 0.2, 0.01, 0.15, kp=8, dt=0.004)
    del log["dt"]
    # Two samples read at the very start of the recording
    log["entries"][0]["timestamp"] = log["entries"][1]["timestamp"] = 0.0
    json.dump(log, open(raw / "0.json", "w"))
    processed = tmp_path / "processed"
    processed.mkdir()
    run("bam.process", "--raw", str(raw), "--logdir", str(processed), cwd=tmp_path)
    entries = json.load(open(processed / "0.json"))["entries"]
    assert all(np.isfinite(e["position"]) for e in entries)


@pytest.mark.parametrize("delay", [0.01, 0.3])
def test_process_with_a_late_first_sample(tmp_path, delay):
    raw = tmp_path / "raw"
    raw.mkdir()
    log = make_log("sin_sin", 1.0, 0.2, 0.01, 0.15, kp=8, dt=0.002)
    del log["dt"]
    log["entries"] = [e for e in log["entries"] if e["timestamp"] >= delay]
    # Measurement noise on the first sample, which an extrapolation amplifies
    log["entries"][0]["position"] += 0.01
    json.dump(log, open(raw / "0.json", "w"))
    processed = tmp_path / "processed"
    processed.mkdir()
    out = run("bam.process", "--raw", str(raw), "--logdir", str(processed), cwd=tmp_path)
    entries = json.load(open(processed / "0.json"))["entries"]
    positions = [e["position"] for e in log["entries"]]
    late = delay > 0.02
    assert ("WARNING" in out) == late
    if late:
        # Nothing is made up before the first sample
        assert entries[0]["timestamp"] == pytest.approx(delay, abs=0.005)
        assert min(positions) <= entries[0]["position"] <= max(positions)
    else:
        assert entries[0]["timestamp"] == 0.0
    np.testing.assert_allclose(np.diff([e["timestamp"] for e in entries]), 0.005)


@pytest.mark.parametrize("start_method", ["default", "spawn"])
def test_fit_with_workers_then_continue_the_study(tmp_path, raw_logs, start_method):
    # The workers must work with any multiprocessing start method: "spawn" is
    # the default on macOS and Windows, "forkserver" on Linux since Python 3.14
    pytest.importorskip("optuna")
    import re

    processed = tmp_path / "processed"
    processed.mkdir()
    run("bam.process", "--raw", str(raw_logs), "--logdir", str(processed), cwd=tmp_path)
    common = ["--logdir", str(processed), "--actuator", "sts3215_12v", "--model", "m1"]
    fit_args = [*common, "--trials", "4", "--workers", "2",
                "--output", str(tmp_path / "a.json")]  # fmt: skip
    if start_method == "default":
        out = run("bam.fit", *fit_args, cwd=tmp_path)
    else:
        code = (
            "import multiprocessing, sys\n"
            f"multiprocessing.set_start_method({start_method!r})\n"
            "import bam.fit\n"
            "assert bam.fit.worker_context().get_start_method() == 'spawn'\n"
            "bam.fit.main(sys.argv[1:])\n"
        )
        result = subprocess.run(
            [sys.executable, "-c", code, *fit_args], cwd=tmp_path,
            capture_output=True, text=True, env=subprocess_env(),
        )  # fmt: skip
        assert result.returncode == 0, result.stdout + result.stderr
        out = result.stdout
    name = re.search(r"Study (study_\S+)", out).group(1)
    assert json.load(open(tmp_path / "a.json"))["model"] == "m1"

    run(
        "bam.fit", *common, "--trials", "3", "--load-study", name,
        "--output", str(tmp_path / "b.json"), cwd=tmp_path,
    )  # fmt: skip
    import optuna

    study = optuna.load_study(study_name=name, storage=f"sqlite:///{tmp_path}/study.db")
    # 4 trials for each of the 2 workers, then 3 more
    assert len(study.trials) == 11


def test_mae_with_the_mujoco_backend(tmp_path, raw_logs):
    pytest.importorskip("mujoco")
    processed = tmp_path / "processed"
    processed.mkdir()
    run("bam.process", "--raw", str(raw_logs), "--logdir", str(processed), cwd=tmp_path)

    import bam

    params = str(Path(bam.__file__).parent / "params" / "feetech_sts3215_12V")
    results = {}
    for backend in ([], ["--mujoco"]):
        out = tmp_path / f"mae{len(backend)}.json"
        run(
            "bam.mae", "--params", params, "--logdir", str(processed),
            "--json", str(out), *backend, cwd=tmp_path,
        )  # fmt: skip
        results[bool(backend)] = json.load(open(out))
    assert set(results[False]) == {f"m{i}" for i in range(1, 7)}
    for name in results[False]:
        # Both backends agree within 2 mrad
        assert results[True][name]["mean"] == pytest.approx(
            results[False][name]["mean"], abs=0.002
        )


def test_fit_with_fixed_parameters(tmp_path, raw_logs):
    pytest.importorskip("optuna")
    processed = tmp_path / "processed"
    processed.mkdir()
    run("bam.process", "--raw", str(raw_logs), "--logdir", str(processed), cwd=tmp_path)
    run(
        "bam.fit", "--logdir", str(processed), "--actuator", "sts3215_12v",
        "--model", "m1", "--trials", "5", "--set", "{'kt': 1.5, 'R': 3.0}",
        "--output", str(tmp_path / "p.json"), cwd=tmp_path,
    )  # fmt: skip
    data = json.load(open(tmp_path / "p.json"))
    assert (data["kt"], data["R"]) == (1.5, 3.0)
    out = run(
        "bam.fit", "--logdir", str(processed), "--actuator", "sts3215_12v",
        "--model", "m1", "--eval", "--output", str(tmp_path / "p.json"),
        cwd=tmp_path,
    )  # fmt: skip
    assert "Score:" in out


@pytest.fixture
def processed_logs(tmp_path, raw_logs):
    processed = tmp_path / "processed"
    processed.mkdir()
    run("bam.process", "--raw", str(raw_logs), "--logdir", str(processed), cwd=tmp_path)
    return processed


def tools_env():
    pytest.importorskip("matplotlib")
    return subprocess_env(MPLBACKEND="Agg")


def run_tool(*args, cwd):
    result = subprocess.run(
        [sys.executable, "-m", *args], cwd=cwd, capture_output=True, text=True,
        env=tools_env(),
    )  # fmt: skip
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout


def bundled(params):
    import bam

    return str(Path(bam.__file__).parent / "params" / params)


@pytest.mark.parametrize("backend", ["--sim", "--sim-mujoco"])
def test_plot(tmp_path, processed_logs, backend):
    out = run_tool(
        "bam.plot", "--logdir", str(processed_logs), "--actuator", "sts3215_12v",
        "--params", bundled("feetech_sts3215_12V/m6.json"), backend, cwd=tmp_path,
    )  # fmt: skip
    assert out.count("MAE") == 4


def test_animate(tmp_path, processed_logs):
    log = sorted(processed_logs.glob("*.json"))[0]
    run_tool(
        "bam.animate", "--log", str(log), "--actuator", "sts3215_12v",
        "--params", bundled("feetech_sts3215_12V/m6.json"), "--fps", "5",
        "--save", str(tmp_path / "anim.gif"), cwd=tmp_path,
    )  # fmt: skip
    assert (tmp_path / "anim.gif").stat().st_size > 0


def test_other_tools(tmp_path, raw_logs):
    run_tool("bam.drive_backdrive", "--params", bundled("mx64/m6.json"),
             "--max_torque", "2", cwd=tmp_path)  # fmt: skip
    out = run_tool("bam.trajectory_sim", "--params", bundled("xl330/m4.json"),
                   bundled("xl330/m6.json"), cwd=tmp_path)  # fmt: skip
    assert "MAE against" in out
    out = run_tool("bam.jitter", "--logdir", str(raw_logs), cwd=tmp_path)
    assert "Loaded 4 logs" in out
    out = run_tool("bam.to_mujoco", "--params", bundled("waveshare_st3025/m1.json"),
                   "--kp", "16", "--vin", "12", cwd=tmp_path)  # fmt: skip
    assert "kp" in out


def test_mae_box_plot(tmp_path, processed_logs):
    out = run_tool(
        "bam.mae", "--params", bundled("feetech_sts3215_12V"), "--logdir",
        str(processed_logs), "--sort", cwd=tmp_path,
    )  # fmt: skip
    assert out.count("MAE =") == 6
