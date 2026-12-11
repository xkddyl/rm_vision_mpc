"""Offline differentiable cart-pole reference generation with fixed LQR.

Uses only the synthetic cart-pole in cartpole_lab. No robotics middleware,
external plant parameters, sensor inputs, deployment adapters or hardware I/O.
"""
import argparse
import json
import time
from pathlib import Path

import jax
import jax.numpy as jnp
import numpy as np

from cartpole_lab import environment as env, lqr

# Synthetic teaching task: keep the pendulum upright while settling the cart
# at a fixed sampled position on its virtual rail. No moving target.
GOAL_LIMIT = 0.4
REFERENCE_OFFSET = 0.25
HOLD = 5  # low-level integrator steps per high-level decision


def sample_tasks(key, count):
    k1, k2 = jax.random.split(key)
    return env.initial_states(k1, count), jax.random.uniform(
        k2, (count,), minval=-GOAL_LIMIT, maxval=GOAL_LIMIT
    )


def initialize(key):
    return {
        "w1": 0.15 * jax.random.normal(key, (5, 32)),
        "b1": jnp.zeros(32),
        "w2": jnp.zeros(32),
        "b2": jnp.asarray(0.0),
    }


def cart_reference(params, state, goal):
    obs = jnp.concatenate((state - jnp.array([goal, 0., 0., 0.]), goal[None]))
    hidden = jnp.tanh(obs @ params["w1"] + params["b1"])
    return goal + REFERENCE_OFFSET * jnp.tanh(hidden @ params["w2"] + params["b2"])


def low_level(k, state, ref):
    # Only the reference depends on the actor; the LQR gain is fixed.
    return lqr.action(jax.lax.stop_gradient(k), state - jnp.array([ref, 0., 0., 0.]))


def rollout(params, k, initial, goal, decisions, learned=True):
    def outer(state, _):
        ref = cart_reference(params, state, goal) if learned else goal

        def inner(s, _):
            force = low_level(k, s, ref)
            cost = env.cost(s - jnp.array([goal, 0., 0., 0.]), force)
            nxt = env.step(s, force)
            return nxt, (cost, jnp.abs(nxt[2]), jnp.abs(nxt[0]),
                         jnp.abs(force) >= env.FORCE_MAX - 1e-5)

        return jax.lax.scan(inner, state, None, length=HOLD)

    last, (costs, angles, positions, saturation) = jax.lax.scan(
        outer, initial, None, length=decisions
    )
    terminal = env.cost(last - jnp.array([goal, 0., 0., 0.]), 0.)
    score = jnp.mean(costs) + terminal / (decisions * HOLD)
    return score, jnp.abs(last[0] - goal), jnp.max(angles), jnp.max(positions), jnp.mean(saturation)


def batch_metrics(params, k, tasks, decisions, learned=True):
    states, goals = tasks
    return jax.vmap(lambda s, g: rollout(params, k, s, g, decisions, learned))(states, goals)


def objective(params, k, tasks, decisions):
    return jnp.mean(batch_metrics(params, k, tasks, decisions)[0])


def summarize(metrics):
    costs, final_errors, angles, rail, saturation = [np.asarray(v) for v in metrics]
    if not all(np.isfinite(v).all() for v in (costs, final_errors, angles, rail, saturation)):
        raise FloatingPointError("non-finite evaluation")
    return {
        "mean_cost": float(costs.mean()),
        "p95_cost": float(np.quantile(costs, .95)),
        "mean_final_cart_error_m": float(final_errors.mean()),
        "max_abs_pole_angle_rad": float(angles.max()),
        "max_abs_cart_position_m": float(rail.max()),
        "mean_force_saturation_fraction": float(saturation.mean()),
        # Teaching criterion, not a physical safety guarantee.
        "upright_within_0p25_rad_fraction": float(np.mean(angles <= .25)),
    }


def finite(tree):
    return all(np.isfinite(np.asarray(x)).all() for x in jax.tree.leaves(tree))


def optimize(config, seed, output):
    batch, decisions, epochs, eval_count = (int(config[n]) for n in
        ("batch", "decisions", "epochs", "eval_count"))
    lr = float(config["learning_rate"])
    if min(batch, decisions, epochs, eval_count) < 1 or not np.isfinite(lr) or lr <= 0:
        raise ValueError("invalid training configuration")
    output.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    key, init_key, val_key = jax.random.split(jax.random.PRNGKey(seed), 3)
    params = initialize(init_key)
    k = lqr.gain()
    k_before = np.asarray(k).copy()
    validation = sample_tasks(val_key, eval_count)
    # Independent fixed test population, shared across methods and seeds.
    test_tasks = sample_tasks(jax.random.PRNGKey(874213), eval_count)
    loss = jax.jit(lambda p, t: objective(p, k, t, decisions))
    grad = jax.jit(jax.value_and_grad(lambda p, t: objective(p, k, t, decisions)))
    evaluate = jax.jit(lambda p, t: batch_metrics(p, k, t, decisions))
    baseline = jax.jit(lambda t: batch_metrics(params, k, t, decisions, learned=False))
    best = params
    best_cost = initial_cost = float(loss(params, validation))
    baseline_cost = summarize(baseline(validation))["mean_cost"]
    m = jax.tree.map(jnp.zeros_like, params)
    v = jax.tree.map(jnp.zeros_like, params)
    history = []
    for i in range(1, epochs + 1):
        key, sk = jax.random.split(key)
        value, grads = grad(params, sample_tasks(sk, batch))
        if not np.isfinite(float(value)) or not finite(grads):
            raise FloatingPointError(f"non-finite loss/gradient at epoch {i}")
        norm = jnp.sqrt(sum(jnp.sum(x*x) for x in jax.tree.leaves(grads)))
        grads = jax.tree.map(lambda x: x*jnp.minimum(1., 1./(norm+1e-8)), grads)
        m = jax.tree.map(lambda a,b: .9*a+.1*b, m, grads)
        v = jax.tree.map(lambda a,b: .999*a+.001*b*b, v, grads)
        params = jax.tree.map(lambda p,a,b: p-lr*(a/(1-.9**i))/(jnp.sqrt(b/(1-.999**i))+1e-8), params,m,v)
        score = float(loss(params, validation))
        if not np.isfinite(score) or not finite(params):
            raise FloatingPointError(f"non-finite parameter/validation at epoch {i}")
        history.append({"epoch": i, "train_loss": float(value), "validation_loss": score,
                        "gradient_norm": float(norm)})
        if score < best_cost:
            best, best_cost = params, score
    np.savez(output / "policy.npz", **{n: np.asarray(a) for n, a in best.items()})
    with np.load(output / "policy.npz", allow_pickle=False) as data:
        restored = {n: jnp.asarray(data[n]) for n in best}
    roundtrip = all(np.array_equal(np.asarray(best[n]), np.asarray(restored[n])) for n in best)
    fixed = np.array_equal(k_before, np.asarray(k))
    if not roundtrip or not fixed:
        raise AssertionError("checkpoint or frozen-LQR check failed")
    report = {
        "seed": seed, "device": str(jax.devices()[0]), "config": config,
        "initial_validation_cost": initial_cost, "best_validation_cost": best_cost,
        "fixed_lqr_validation_cost": baseline_cost, "elapsed_s": time.monotonic()-started,
        "lqr_unchanged": bool(fixed), "checkpoint_roundtrip": bool(roundtrip),
        "test": {"learned_reference": summarize(evaluate(restored, test_tasks)),
                 "fixed_goal_lqr": summarize(baseline(test_tasks))},
    }
    (output / "metrics.json").write_text(json.dumps(report, indent=2) + "\n")
    (output / "history.json").write_text(json.dumps(history, indent=2) + "\n")
    print(json.dumps(report, indent=2), flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text())
    seeds = cfg["seeds"]
    if not seeds or len(seeds) != len(set(seeds)):
        raise ValueError("nonempty, distinct seeds required")
    args.output.mkdir(parents=True, exist_ok=False)
    reports = [optimize(cfg, int(seed), args.output / f"seed_{seed}") for seed in seeds]
    learned = np.array([r["test"]["learned_reference"]["mean_cost"] for r in reports])
    fixed = np.array([r["test"]["fixed_goal_lqr"]["mean_cost"] for r in reports])
    summary = {"seeds": seeds, "device": str(jax.devices()[0]),
               "learned_test_cost_mean": float(learned.mean()),
               "learned_test_cost_std": float(learned.std()),
               "fixed_lqr_test_cost_mean": float(fixed.mean()),
               "relative_cost_change_percent": float(100*(learned.mean()/fixed.mean()-1)),
               "all_frozen_lqr": all(r["lqr_unchanged"] for r in reports),
               "all_checkpoint_roundtrip": all(r["checkpoint_roundtrip"] for r in reports),
               "note": "Finite-horizon synthetic benchmark; not a stability proof or hardware result."}
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 5))
    for r in reports:
        h = json.loads((args.output / f"seed_{r['seed']}" / "history.json").read_text())
        ax.plot([i["epoch"] for i in h], [i["validation_loss"] for i in h], label=f"Seed {r['seed']}")
    ax.axhline(np.mean([r["fixed_lqr_validation_cost"] for r in reports]), linestyle="--", label="Fixed LQR (mean validation)")
    ax.set(xlabel="Epoch", ylabel="Mean trajectory cost", title="Cart-pole: learned reference with fixed LQR")
    ax.legend(); fig.tight_layout(); fig.savefig(args.output / "learning_curve.png", dpi=140); plt.close(fig)


if __name__ == "__main__":
    main()
