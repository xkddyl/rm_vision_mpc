"""Episode metrics, paired uncertainty, and output for the cart-pole evaluation."""
import csv

import numpy as np

from cartpole_lab import environment as env
from . import protocol as p


def episode_metrics(trajectory, goals):
    states, loss, commands = map(np.asarray, trajectory)
    finite_state = np.isfinite(states).all(axis=-1)
    finite_step = np.pad(np.isfinite(commands), ((0, 0), (1, 0)), constant_values=True)
    invalid = ~(finite_state & finite_step)
    angle = np.abs(states[:, :, 2])
    rail = np.abs(states[:, :, 0])
    angle_failure = finite_state & (angle > p.ANGLE_LIMIT)
    rail_failure = finite_state & (rail > p.RAIL_LIMIT)
    invalid[:, -1] |= ~np.isfinite(loss)
    breach = angle_failure | rail_failure | invalid
    failed = breach.any(axis=1)
    final_finite = finite_state[:, -1]
    return {
        "loss": np.where(invalid.any(axis=1), np.nan, loss),
        "failed": failed,
        "first_failure_step": np.where(failed, breach.argmax(axis=1), -1),
        "angle_limit_exceeded": angle_failure.any(axis=1),
        "rail_limit_exceeded": rail_failure.any(axis=1),
        "nonfinite": invalid.any(axis=1),
        "final_cart_error_m": np.where(final_finite, np.abs(states[:, -1, 0] - goals), np.nan),
        "final_angle_rad": np.where(final_finite, angle[:, -1], np.nan),
        "final_cart_speed_m_s": np.where(final_finite, np.abs(states[:, -1, 1]), np.nan),
        "final_angular_speed_rad_s": np.where(final_finite, np.abs(states[:, -1, 3]), np.nan),
        "saturation_fraction": np.mean(np.abs(commands) >= env.FORCE_MAX - 1e-5, axis=1),
    }


def paired_bootstrap(delta):
    """Rows are fixed checkpoints, columns are matched independent test tasks."""
    complete = np.isfinite(delta).all(axis=0)
    by_task = delta[:, complete].mean(axis=0)
    count = len(by_task)
    interval = None
    if count > 1:
        rng = np.random.default_rng(p.BOOTSTRAP_KEY)
        resampled = rng.integers(0, count, size=(p.BOOTSTRAP_DRAWS, count))
        interval = np.quantile(by_task[resampled].mean(axis=1), [.025, .975]).tolist()
    return {"mean": float(by_task.mean()) if count else None, "ci95": interval,
            "complete_tasks": count, "excluded_tasks": len(complete) - count}


def method_summary(metrics):
    summary = {"episodes": int(metrics[0]["failed"].size * len(metrics))}
    for key in metrics[0]:
        if key == "first_failure_step":
            continue
        values = np.concatenate([m[key] for m in metrics])
        if values.dtype == np.bool_:
            summary[f"{key}_count"] = int(values.sum())
            summary[f"{key}_rate"] = float(values.mean())
        else:
            finite = values[np.isfinite(values)]
            summary[key] = {"mean": float(finite.mean()) if finite.size else None,
                            "p95": float(np.quantile(finite, .95)) if finite.size else None,
                            "finite_episodes": int(finite.size)}
    return summary


def summarize(fixed, learned):
    delta = np.stack([m["loss"].astype(np.float64) - fixed["loss"] for m in learned])
    return {
        "fixed_lqr": method_summary([fixed]),
        "learned": method_summary(learned),
        "paired_loss_delta": paired_bootstrap(delta),
        "per_seed": {
            str(seed): {"learned": method_summary([metrics]), "paired_loss_delta": paired_bootstrap(row[None])}
            for seed, metrics, row in zip(p.SEEDS, learned, delta, strict=True)
        },
    }


def csv_row(row):
    return {key: "" if isinstance(value, (float, np.floating)) and not np.isfinite(value) else value
            for key, value in row.items()}


def write_rows(stream, rows):
    writer = None
    for row in rows:
        if writer is None:
            writer = csv.DictWriter(stream, fieldnames=list(row))
            if stream.tell() == 0:
                writer.writeheader()
        writer.writerow(csv_row(row))


def episode_rows(name, initial, goals, signs, fixed, learned):
    for seed, metrics in zip(p.SEEDS, learned, strict=True):
        for i, (state, goal, sign) in enumerate(zip(initial, goals, signs, strict=True)):
            yield {
                "scenario": name, "task_id": i, "policy_seed": seed, "goal_m": goal, "pulse_sign": sign,
                **dict(zip(("x0_m", "v0_m_s", "theta0_rad", "omega0_rad_s"), state, strict=True)),
                **{f"lqr_{key}": values[i] for key, values in fixed.items()},
                **{f"learned_{key}": values[i] for key, values in metrics.items()},
                "loss_delta": float(metrics["loss"][i]) - float(fixed["loss"][i]),
            }


def curve(states, goals, metrics):
    position = np.abs(states[:, :, 0] - goals[:, None])
    angle = np.abs(states[:, :, 2])
    valid = np.isfinite(states).all(axis=-1)
    step = np.arange(states.shape[1])
    first = metrics["first_failure_step"][:, None]
    # Quantiles describe finite states at the indicated step; failure counts retain all tasks.
    p95_position = np.full(step.shape, np.nan)
    p95_angle = np.full(step.shape, np.nan)
    has_data = valid.any(axis=0)
    p95_position[has_data] = np.nanquantile(np.where(valid, position, np.nan)[:, has_data], .95, axis=0)
    p95_angle[has_data] = np.nanquantile(np.where(valid, angle, np.nan)[:, has_data], .95, axis=0)
    return {"time_s": step * env.DT, "p95_cart_error_m": p95_position, "p95_abs_angle_rad": p95_angle,
            "finite_episodes": valid.sum(axis=0),
            "cumulative_failure_rate": ((first >= 0) & (first <= step)).mean(axis=0)}


def curve_rows(name, curves):
    for method, data in curves.items():
        for values in zip(*data.values(), strict=True):
            yield {"scenario": name, "controller": method, **dict(zip(data, values, strict=True))}


def plot(output, reports, curves):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with plt.rc_context({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False}):
        fig, ax = plt.subplots(figsize=(9, 5.5), layout="constrained")
        for i, report in enumerate(reports):
            delta = report["paired_loss_delta"]
            if delta["mean"] is not None:
                if delta["ci95"] is not None:
                    ax.hlines(i, *np.array(delta["ci95"]) * 1000, color="#225e89", lw=2)
                ax.scatter(delta["mean"] * 1000, i, color="#225e89", zorder=3)
        ax.axvline(0, color="#545e66", ls="--")
        ax.set(yticks=range(len(reports)), yticklabels=[r["name"].replace("_", " ") for r in reports],
               xlabel="Learned minus fixed LQR loss (× 0.001)", title="Paired mean loss differences and 95% intervals")
        ax.invert_yaxis()
        ax.grid(axis="x", alpha=.2)
        fig.savefig(output / "paired_loss.png", dpi=160)
        plt.close(fig)

        selected = [s for s in p.SCENARIOS if s.name == "cart_pulse" or s.decisions > 20]
        fig, axes = plt.subplots(len(selected), 3, figsize=(12, 9), layout="constrained")
        columns = {"p95_cart_error_m": "P95 cart error (m)", "p95_abs_angle_rad": "P95 absolute angle (rad)",
                   "cumulative_failure_rate": "Cumulative failure (%)"}
        colors = {"fixed_lqr": "#212b33", "learned_7": "#20719e", "learned_17": "#a14a30", "learned_27": "#35836d"}
        for row, scenario in enumerate(selected):
            for ax, (field, label) in zip(axes[row], columns.items(), strict=True):
                for method, data in curves[scenario.name].items():
                    scale = 100 if field == "cumulative_failure_rate" else 1
                    ax.plot(data["time_s"], data[field] * scale, color=colors[method],
                            ls="--" if method == "fixed_lqr" else "-", label=method.replace("_", " "),
                            alpha=.85, lw=1.2)
                for start, stop, _ in scenario.pulses:
                    ax.axvspan(start * env.DT, stop * env.DT, color="#718295", alpha=.17, lw=0)
                if field == "p95_abs_angle_rad":
                    ax.axhline(p.ANGLE_LIMIT, color="#777777", lw=.8, ls=":")
                ax.set(xlabel="Time (s)", ylabel=label)
                ax.grid(alpha=.15)
            axes[row, 0].set_title(scenario.name.replace("_", " "), loc="left", fontweight="bold")
        handles, labels = axes[0, 0].get_legend_handles_labels()
        fig.legend(handles, labels, loc="outside upper center", ncol=4, frameon=False)
        fig.savefig(output / "balance_curves.png", dpi=160)
        plt.close(fig)
