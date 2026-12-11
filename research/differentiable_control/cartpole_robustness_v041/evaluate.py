"""Evaluate three V0.4 checkpoints against the same fixed LQR on matched tasks."""
import argparse
import hashlib
import json
import platform
import shutil
import time
from dataclasses import asdict
from pathlib import Path

import jax
import jax.numpy as jnp
import numpy as np

from cartpole_hier_v04 import benchmark as v04
from cartpole_lab import environment as env, lqr
from . import protocol as p, results

ROOT = Path(__file__).resolve().parents[1]
PARAMETER_SHAPES = {"w1": (5, 32), "b1": (32,), "w2": (32,), "b2": ()}
REPLAY_SAME_BACKEND_ATOL = 2e-7
REPLAY_ARCHIVED_ATOL = {"mean_cost": 2e-7, "mean_final_cart_error_m": 2e-6}


def load_policy(path):
    with np.load(path, allow_pickle=False) as data:
        if set(data.files) != PARAMETER_SHAPES.keys():
            raise ValueError(f"unexpected parameter keys in {path}")
        params = {}
        for key, shape in PARAMETER_SHAPES.items():
            array = data[key]
            if array.shape != shape or array.dtype != np.float32 or not np.isfinite(array).all():
                raise ValueError(f"invalid {key} in {path}: expected finite float32 {shape}")
            params[key] = jnp.asarray(array)
    return params


def source_manifest(v04_run):
    sources = [ROOT / "README_HIER_V04.md", ROOT / "scripts/train_hier_v04.sh", ROOT / "tests/test_hier_v04.py"]
    sources += sorted(ROOT.glob("configs/hier_v04_*.json"))
    sources += sorted(ROOT.glob("evidence/hier_v04_*.txt"))
    sources += sorted(ROOT.glob("cartpole_hier_v04/*.py"))
    sources += sorted(ROOT.glob("cartpole_lab/*.py"))
    manifest = {}
    for prefix, base, paths in (("project", ROOT, sources), ("v04_run", v04_run, v04_run.rglob("*"))):
        for path in sorted(paths):
            if path.is_file():
                with path.open("rb") as stream:
                    manifest[f"{prefix}/{path.relative_to(base).as_posix()}"] = hashlib.file_digest(stream, "sha256").hexdigest()
    return manifest


def tensor_digest(tensors):
    digest = hashlib.sha256()
    for leaf in jax.tree.leaves(tensors):
        digest.update(np.asarray(leaf).tobytes())
    return digest.hexdigest()


def verify_replay(v04_run, report, params, gain):
    comparisons = []
    states, goals, _, _ = p.tasks(p.SCENARIOS[0])
    decisions = p.SCENARIOS[0].decisions
    old_fixed = v04.summarize(jax.jit(lambda: v04.batch_metrics(
        params[p.SEEDS[0]], gain, (states, goals), decisions, learned=False
    ))())
    old_learned = jax.jit(lambda policy: v04.batch_metrics(policy, gain, (states, goals), decisions))
    for seed in p.SEEDS:
        archived = json.loads((v04_run / f"seed_{seed}/metrics.json").read_text())["test"]
        for method, reference, simulated in (
            ("fixed_goal_lqr", old_fixed, report["fixed_lqr"]),
            ("learned_reference", v04.summarize(old_learned(params[seed])), report["per_seed"][str(seed)]["learned"]),
        ):
            for old_key, new_key in (("mean_cost", "loss"), ("mean_final_cart_error_m", "final_cart_error_m")):
                old, new = archived[method][old_key], simulated[new_key]["mean"]
                same_backend = reference[old_key]
                archive_gap = abs(new - old) if new is not None else None
                same_backend_gap = abs(new - same_backend) if new is not None else None
                comparisons.append({"seed": seed, "controller": method, "metric": old_key,
                                    "archived": old, "original_code_same_backend": same_backend, "replayed": new,
                                    "archived_absolute_difference": archive_gap,
                                    "same_backend_absolute_difference": same_backend_gap,
                                    "matches": new is not None and archive_gap <= REPLAY_ARCHIVED_ATOL[old_key]
                                    and same_backend_gap <= REPLAY_SAME_BACKEND_ATOL})
    return {"archived_absolute_tolerance": REPLAY_ARCHIVED_ATOL,
            "same_backend_absolute_tolerance": REPLAY_SAME_BACKEND_ATOL,
            "all_match": all(c["matches"] for c in comparisons),
            "comparisons": comparisons}


def evaluate_scenario(scenario, params, gain):
    states, goals, disturbance, signs = p.tasks(scenario)
    args = (gain, states, goals, disturbance, scenario.cart_mass, scenario.pole_mass)
    trajectories = {"fixed_lqr": p.batch_rollout(params[p.SEEDS[0]], *args, learned=False)}
    for seed, policy in params.items():
        trajectories[f"learned_{seed}"] = p.batch_rollout(policy, *args, learned=True)
    initial, goals = np.asarray(states), np.asarray(goals)
    metrics = {method: results.episode_metrics(trajectory, goals) for method, trajectory in trajectories.items()}
    curves = {method: results.curve(np.asarray(trajectory[0]), goals, metrics[method])
              for method, trajectory in trajectories.items()}
    fixed = metrics["fixed_lqr"]
    learned = [metrics[f"learned_{seed}"] for seed in p.SEEDS]
    report = {**asdict(scenario), "horizon_s": scenario.decisions * v04.HOLD * env.DT,
              "tasks": len(goals), **results.summarize(fixed, learned)}
    return report, results.episode_rows(scenario.name, initial, goals, signs, fixed, learned), curves


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v04-run", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--test-record", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    started = time.monotonic()
    v04_run, output = args.v04_run.resolve(), args.output.resolve()
    if output.is_relative_to(v04_run):
        parser.error("output must be outside the original V0.4 run")
    archived = json.loads((v04_run / "summary.json").read_text())
    if sorted(archived["seeds"]) != list(p.SEEDS):
        parser.error(f"expected V0.4 run for seeds {p.SEEDS}")
    before = source_manifest(v04_run)
    params = {seed: load_policy(v04_run / f"seed_{seed}/policy.npz") for seed in p.SEEDS}
    gain = lqr.gain()
    tensor_before = {f"policy_{seed}": tensor_digest(params[seed]) for seed in p.SEEDS}
    tensor_before["nominal_lqr"] = tensor_digest(gain)
    output.mkdir(parents=True, exist_ok=False)
    if args.test_record:
        shutil.copyfile(args.test_record, output / "tests.txt")

    reports, curves = [], {}
    with (output / "paired_episodes.csv").open("w", newline="") as episodes, \
         (output / "curves.csv").open("w", newline="") as curve_file:
        for scenario in p.SCENARIOS:
            report, rows, curves[scenario.name] = evaluate_scenario(scenario, params, gain)
            results.write_rows(episodes, rows)
            results.write_rows(curve_file, results.curve_rows(scenario.name, curves[scenario.name]))
            reports.append(report)
            print(f"{scenario.name}: {report['tasks']} tasks, {report['horizon_s']:g} s", flush=True)
    replay = verify_replay(v04_run, reports[0], params, gain)
    results.plot(output, reports, curves)
    after = source_manifest(v04_run)
    tensor_after = {f"policy_{seed}": tensor_digest(params[seed]) for seed in p.SEEDS}
    tensor_after["nominal_lqr"] = tensor_digest(gain)
    changed = sorted(key for key in before.keys() | after.keys() if before.get(key) != after.get(key))
    tensor_checks = {key: {"sha256_before": value, "sha256_after": tensor_after[key],
                            "unchanged": value == tensor_after[key]} for key, value in tensor_before.items()}
    integrity = {"source_files_unchanged": not changed, "changed_files": changed,
                 "source_sha256_before": before, "source_sha256_after": after, "tensors": tensor_checks}
    integrity_pass = not changed and all(check["unchanged"] for check in tensor_checks.values())
    report = {
        "version": "0.4.1", "v04_run": v04_run.name, "policy_seeds": p.SEEDS,
        "python": platform.python_version(), "jax": jax.__version__, "numpy": np.__version__,
        "device": str(jax.devices()[0]), "elapsed_s": time.monotonic() - started,
        "protocol": {"dt_s": env.DT, "hold_steps": v04.HOLD, "actuator_limit_n": env.FORCE_MAX,
                     "pole_length_m": env.l, "gravity_m_s2": env.g, "goal_limit_m": v04.GOAL_LIMIT,
                     "nominal_lqr_gain": np.asarray(gain).tolist(), "failure_angle_rad": p.ANGLE_LIMIT,
                     "failure_rail_m": p.RAIL_LIMIT, "v04_replay_key": p.REPLAY_KEY, "robustness_key": p.TEST_KEY,
                     "pulse_sign_key": p.PULSE_SIGN_KEY, "bootstrap_key": p.BOOTSTRAP_KEY,
                     "bootstrap_draws": p.BOOTSTRAP_DRAWS, "bootstrap_confidence": .95,
                     "pulse_units": "start step, exclusive end step, N before task sign",
                     "paired_delta": "learned minus fixed LQR; percentile bootstrap over matched tasks, "
                                     "averaging the three fixed policies within task for the aggregate interval",
                     "missing_data": "nonfinite rollouts count as failures; loss intervals use complete task pairs",
                     "failure_rule": "first threshold crossing or nonfinite value, including the initial state; "
                                     "rollouts continue for finite states through the full horizon",
                     "scope": "finite-horizon simulation of a synthetic cart-pole"},
        "checks": {"all_pass": integrity_pass and replay["all_match"], "v04_replay": replay,
                   "frozen_tensors_and_original_files": integrity},
        "scenarios": reports,
    }
    (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    if not report["checks"]["all_pass"]:
        raise SystemExit(f"evaluation checks failed: {output / 'report.json'}")


if __name__ == "__main__":
    main()
