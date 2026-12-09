# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import argparse
import os
import socket
from datetime import datetime
import sys
import multiprocessing
import numpy as np
import json
from copy import deepcopy
import time
import optuna

wandb = None  # imported by setup() with --wandb

from .logs import Logs
from .model import models, Model, load_model
from . import message
from . import simulate
from .actuators import actuators

arg_parser = argparse.ArgumentParser()
arg_parser.add_argument("--logdir", type=str, required=True)
arg_parser.add_argument("--output", type=str, default="params.json")
arg_parser.add_argument("--method", type=str, default="cmaes")
arg_parser.add_argument("--actuator", type=str, required=True)
arg_parser.add_argument("--model", type=str, required=True)
arg_parser.add_argument("--trials", type=int, default=100_000)
arg_parser.add_argument("--workers", type=int, default=1)
arg_parser.add_argument(
    "--load-study",
    type=str,
    default=None,
    help="Continue a study saved in study.db (studies are saved there when "
    "--workers is above 1, and their name is printed at the start)",
)
arg_parser.add_argument("--reset_period", default=None, type=float)
arg_parser.add_argument("--wandb", action="store_true")
arg_parser.add_argument("--set", type=str, default="")
arg_parser.add_argument("--validation_kp", type=int, default=0)
arg_parser.add_argument("--eval", action="store_true")

# Set by setup(), in the main process and in each worker
args = None
params_json_filename = None
logs = None
logs_batch = None
validation_batch = None


def setup(argv: list, worker: bool = False) -> None:
    """Parse the arguments and load the logs.

    The workers call it too: they may run in a fresh interpreter (the "spawn"
    start method, the default on macOS and Windows), which only has this
    module, not the state of the main process.
    """
    global args, params_json_filename, logs, logs_batch, validation_batch, wandb
    args = arg_parser.parse_args(argv)

    if args.wandb and not worker:
        # Only needed to log the run, with --wandb (by the main process)
        import wandb

    # Json params file
    params_json_filename = args.output
    if not params_json_filename.endswith(".json"):
        params_json_filename = f"output/params_{params_json_filename}.json"
    if not args.eval and not worker:
        json.dump({}, open(params_json_filename, "w"))

    logs = Logs(args.logdir)
    if not args.eval and args.validation_kp > 0:
        validation_logs = logs.split(args.validation_kp)
        validation_batch = validation_logs.make_batch()
        if not worker:
            print(f"{len(validation_logs.logs)} logs splitted for validation")
        if len(validation_logs.logs) == 0:
            raise ValueError("No logs for validation")
    logs_batch = logs.make_batch()


def compute_score(model: Model, log: dict) -> float:
    simulator = simulate.Simulator(model)
    result = simulator.rollout_log(
        log, reset_period=args.reset_period, simulate_control=True
    )
    positions = np.array(result[0])
    log_positions = np.array([entry["position"] for entry in log["entries"]])

    return np.mean(np.abs(positions - log_positions))


def compute_scores(model: Model, compute_logs=None):
    scores = 0
    for log in compute_logs.logs:
        # t0 = time.time()
        scores += compute_score(model, log)
        # t1 = time.time()
        # elapsed = t1 - t0
        # print(f"Durations: {elapsed:.6f} s")

    return scores / len(compute_logs.logs)


def make_model() -> Model:
    model = models[args.model]()
    model.set_actuator(actuators[args.actuator]())

    if args.set != "":
        parameters = model.get_parameters()
        values = eval(args.set)
        for key in values:
            parameters[key].value = values[key]
            parameters[key].optimize = False

    return model


def objective(trial):
    model = make_model()

    parameters = model.get_parameters()
    for name in parameters:
        parameter = parameters[name]
        if parameter.optimize:
            parameter.value = trial.suggest_float(name, parameter.min, parameter.max)

    return compute_score(model, logs_batch)


last_log = time.time()
last_params_sync = time.time()
wandb_run = None


def sync_params_to_files():
    """Copy the current best params into the run's Files tab as params.json.

    Writes params.json into the run directory (same path each time, so the Files
    tab shows a single file that is updated in place, no version history) and
    uploads it immediately with ``policy="now"``. ``now`` is used rather than a
    ``live`` watcher because the file is (re)created after ``wandb.init`` and a
    live glob registered at init does not reliably pick that up.
    """
    if wandb_run is None:
        return
    dst = os.path.join(wandb_run.dir, "params.json")
    with open(params_json_filename) as src:
        content = src.read()
    with open(dst, "w") as out:
        out.write(content)
    wandb.save(dst, base_path=wandb_run.dir, policy="now")


def save_best_params(study) -> dict:
    """Write the best parameters found so far to the output file."""
    data = deepcopy(study.best_params)
    model = make_model()
    model_parameters = model.get_parameters()
    for key in model_parameters:
        if key not in data:
            data[key] = model_parameters[key].value
    data["model"] = args.model
    data["actuator"] = args.actuator

    json.dump(data, open(params_json_filename, "w"))
    return data


def monitor(study, trial):
    global last_log, last_params_sync, wandb_run
    elapsed = time.time() - last_log

    if args.wandb and wandb_run is None:
        wandb_run = wandb.init(
            name=f"{args.output}_{args.model}_{args.logdir}",
            # Set the project where this run will be logged
            project=f"{args.actuator}_identification",
            # Track hyperparameters and run metadata
            config={
                "logdir": args.logdir,
                "model": args.model,
                "hostname": socket.gethostname(),
            },
        )
    if elapsed > 0.2:
        last_log = time.time()
        data = save_best_params(study)
        trial_number = trial.number
        best_value = study.best_value
        wandb_log = {
            "optim/best_value": best_value,
            "optim/trial_number": trial_number,
        }

        model = make_model()
        model_parameters = model.get_parameters()

        if args.validation_kp > 0:
            val_model = load_model(params_json_filename)
            val_best_value = compute_score(val_model, validation_batch)
            wandb_log["optim/val_best_value"] = val_best_value

        print()
        message.bright(f"[Trial {trial_number}, Best score: {best_value}]")
        print(
            message.emphasis(f"Best params found (saved to {params_json_filename}): ")
        )
        for key in data:
            infos, warning = None, None

            if key in model_parameters:
                if model_parameters[key].optimize:
                    infos = f"min: {model_parameters[key].min}, max: {model_parameters[key].max}"
                else:
                    warning = "not optimized"

            message.print_parameter(key, data[key], infos, warning)

            if type(data[key]) == float:
                wandb_log[f"params/{key}"] = data[key]

        if wandb_run is not None:
            wandb.log(wandb_log)

            # Refresh the Files-tab params.json at most ~once a minute.
            if time.time() - last_params_sync > 60:
                last_params_sync = time.time()
                sync_params_to_files()
    sys.stdout.flush()


STUDY_URL = "sqlite:///study.db"


def make_sampler():
    if args.method == "cmaes":
        return optuna.samplers.CmaEsSampler(restart_strategy="bipop")
    elif args.method == "random":
        return optuna.samplers.RandomSampler()
    elif args.method == "nsgaii":
        return optuna.samplers.NSGAIISampler()
    raise ValueError(f"Unknown method: {args.method}")


def run_optimization(study_name: str | None, enable_monitoring: bool):
    """Run the trials of this process. With a study name, the study is shared
    with the other workers through the storage."""
    sampler = make_sampler()
    if study_name is not None:
        study = optuna.load_study(
            study_name=study_name, storage=STUDY_URL, sampler=sampler
        )
    else:
        study = optuna.create_study(sampler=sampler)
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    callbacks = [monitor] if enable_monitoring else []
    study.optimize(objective, n_trials=args.trials, n_jobs=1, callbacks=callbacks)
    return study


def worker(argv: list, study_name: str) -> None:
    """Entry point of the other workers (any multiprocessing start method)."""
    if args is None:
        # Started in a fresh interpreter ("spawn"): load the logs again. A forked
        # worker already has them.
        setup(argv, worker=True)
    run_optimization(study_name, enable_monitoring=False)


def worker_context():
    """The multiprocessing context to start the workers with.

    On Linux, fork: the workers start at once, with the logs already loaded
    (since Python 3.14, the default would be "forkserver", which reloads them).
    Elsewhere, the default of the system ("spawn" on macOS and Windows). A start
    method set explicitly with multiprocessing.set_start_method is kept.
    """
    explicit = multiprocessing.get_start_method(allow_none=True)
    if explicit is None and sys.platform.startswith("linux"):
        return multiprocessing.get_context("fork")
    return multiprocessing.get_context()


def main(argv: list | None = None) -> None:
    if argv is None:
        argv = sys.argv[1:]
    setup(argv)

    if args.eval:
        model = load_model(params_json_filename)
        print(f"Score: {compute_scores(model, logs)}")
        return

    # With several workers, or to continue a study, the study is stored in
    # study.db
    study_name = None
    if args.workers > 1 or args.load_study is not None:
        study_name = args.load_study or (
            f"study_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        )
        print(f"Study {study_name} in {STUDY_URL}")
        if args.load_study is None:
            optuna.create_study(
                study_name=study_name, storage=STUDY_URL, sampler=make_sampler()
            )

    # The other workers
    workers = []
    context = worker_context()
    for k in range(args.workers - 1):
        p = context.Process(target=worker, args=(argv, study_name))
        p.start()
        workers.append(p)

    study = run_optimization(study_name, enable_monitoring=True)

    # Wait for the other workers, so that their trials are in the final result
    for p in workers:
        p.join()
    if study_name is not None:
        # Reload the study, with the trials of every worker
        study = optuna.load_study(study_name=study_name, storage=STUDY_URL)

    # The monitor saves the best parameters at most every 0.2 s: save the final
    # ones, which may have been found since
    save_best_params(study)

    # Final flush: make sure the last best params reach the Files tab.
    if args.wandb and wandb_run is not None:
        sync_params_to_files()
        wandb.finish()


if __name__ == "__main__":
    main()
