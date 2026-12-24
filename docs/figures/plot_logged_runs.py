"""Figures and metrics from the versioned waypoint logs of laboratorio_5.

Reads laboratorio_5_campos_de_potencial/logs/*.csv, prints a Markdown table with
one row per run and writes two figures next to this script:

    trajectories_20251113.png   four logged trajectories on the six-goal circuit
    force_profile_20251113.png  repulsive force, speed and distance to goal of one run

The goal coordinates are not stored with the logs. CIRCUIT holds the values that
reproduce the logged distance to the active goal from the logged pose; the script
stops if any sample disagrees by more than MAX_GOAL_ERROR_CM.

Usage, from any directory:

    python docs/figures/plot_logged_runs.py
    python docs/figures/plot_logged_runs.py --table-only
"""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.patheffects import withStroke

OUTPUT_DIR = Path(__file__).resolve().parent
LOG_DIR = OUTPUT_DIR.parents[1] / "laboratorio_5_campos_de_potencial" / "logs"

CIRCUIT = np.array(
    [(120, 120), (120, 300), (240, 360), (420, 180), (240, -60), (120, -120)],
    dtype=float,
)
START = np.zeros(2)
MAX_GOAL_ERROR_CM = 5.0
GOAL_CHANGE_CM = 20.0

# Repulsive force at which the blending weight min(|F| / 3.5, 0.85) saturates.
SATURATION_FORCE = 3.5 * 0.85

TRAJECTORY_RUNS = [
    ("velocities_conic_combined_20251113_165346.csv", "Conic, almost no IR detections"),
    ("velocities_conic_combined_20251113_171126.csv", "Conic, with obstacles"),
    ("velocities_quadratic_combined_20251113_173725.csv", "Quadratic, with obstacles"),
    ("velocities_conic_combined_20251113_164607.csv", "Conic, first goal (WP1) not reached"),
]
PROFILE_RUN = "velocities_conic_combined_20251113_171126.csv"

PATH_COLOR = "#257de0"
DETECTION_COLOR = "#f47230"
TEXT = "#191919"
MUTED = "#666666"
GRID = "#e4e4e4"

plt.rcParams.update(
    {
        "font.size": 10,
        "text.color": TEXT,
        "axes.edgecolor": "#c4c4c4",
        "axes.labelcolor": MUTED,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": GRID,
        "grid.linewidth": 0.8,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "lines.solid_capstyle": "round",
        "lines.solid_joinstyle": "round",
    }
)


def load_run(name):
    """Return the log with the active goal index and the force magnitude added."""
    run = pd.read_csv(LOG_DIR / name)
    run["goal"] = (run.distance_cm.diff() > GOAL_CHANGE_CM).cumsum()
    run["force"] = np.hypot(run.fx_repulsive, run.fy_repulsive)

    goals = CIRCUIT[run.goal]
    distance = np.hypot(goals[:, 0] - run.x_cm, goals[:, 1] - run.y_cm)
    error = np.abs(distance - run.distance_cm).max()
    if error > MAX_GOAL_ERROR_CM:
        raise ValueError(f"{name}: goal coordinates disagree by {error:.1f} cm")
    run.attrs["goal_error"] = error
    return run


def summarize(run):
    return {
        "samples": len(run),
        "duration": run.elapsed_s.iloc[-1] - run.elapsed_s.iloc[0],
        "path": np.hypot(run.x_cm.diff(), run.y_cm.diff()).sum(),
        "mean_speed": run.v_linear.mean(),
        "peak_speed": run.v_linear.max(),
        "detections": int((run.num_obstacles > 0).sum()),
        "peak_force": run.force.max(),
        "goal_changes": int(run.goal.iloc[-1]),
        "final_distance": run.distance_cm.iloc[-1],
        "negative_wheel": int(((run.v_left < 0) | (run.v_right < 0)).sum()),
        "period": run.elapsed_s.diff().mean(),
    }


def print_table():
    ideal = np.hypot(*np.diff(np.vstack([START, CIRCUIT]), axis=0).T).sum()
    print(f"Circuit length: {ideal:.1f} cm\n")
    print(
        "| Log | Samples | Duration (s) | Path (cm) | Mean / peak speed (cm/s) "
        "| Samples with detections | Peak force | Goal changes | Final distance (cm) "
        "| Negative wheel commands | Mean period (s) |"
    )
    print("|---|" + "---:|" * 10)
    total, worst = 0, 0.0
    for path in sorted(LOG_DIR.glob("*.csv"), key=lambda p: p.stem[-15:]):
        run = load_run(path.name)
        m = summarize(run)
        total += m["samples"]
        worst = max(worst, run.attrs["goal_error"])
        print(
            f"| {path.name} | {m['samples']} | {m['duration']:.1f} | {m['path']:.0f} "
            f"| {m['mean_speed']:.2f} / {m['peak_speed']:.2f} "
            f"| {m['detections']} ({m['detections'] / m['samples']:.1%}) "
            f"| {m['peak_force']:.1f} | {m['goal_changes']} | {m['final_distance']:.1f} "
            f"| {m['negative_wheel']} | {m['period']:.3f} |"
        )
    print(f"\nSamples: {total}. Largest goal disagreement: {worst:.1f} cm.")

    run = load_run(PROFILE_RUN)
    hit = run[run.num_obstacles > 0]
    print(
        f"{PROFILE_RUN}: {len(hit)} samples with detections, "
        f"{(hit.force >= SATURATION_FORCE).mean():.0%} with the repulsive weight at its cap, "
        f"{(hit.v_linear < 5).mean():.0%} below 5 cm/s."
    )


def plot_trajectories(output):
    planned = np.vstack([START, CIRCUIT])
    names = ["Start", "WP1", "WP2", "WP3", "WP4", "WP5", "Final goal"]
    offsets = [(8, -10), (-8, 1), (-9, 5), (0, 9), (0, 9), (9, -9), (-9, -4)]
    aligns = ["left", "right", "right", "center", "left", "left", "right"]

    fig, axes = plt.subplots(2, 2, figsize=(9.6, 10.0), sharex=True, sharey=True)
    for ax, (name, title) in zip(axes.flat, TRAJECTORY_RUNS):
        run = load_run(name)
        m = summarize(run)
        ax.plot(*planned.T, color="#8a8a8a", linewidth=1.3, linestyle=(0, (5, 3)), zorder=2)
        ax.plot(run.x_cm, run.y_cm, color=PATH_COLOR, linewidth=2, zorder=3)
        hit = run[run.num_obstacles > 0]
        ax.scatter(hit.x_cm, hit.y_cm, s=20, color=DETECTION_COLOR, linewidth=0, zorder=4)
        ax.scatter(*planned.T, s=46, color=TEXT, edgecolor="white", linewidth=1.5, zorder=5)
        for point, label, offset, align in zip(planned, names, offsets, aligns):
            ax.annotate(
                label, point, xytext=offset, textcoords="offset points", ha=align, fontsize=9, zorder=6,
                path_effects=[withStroke(linewidth=3, foreground="white")],
            )
        ax.set_title(title, loc="left", fontsize=11.5, fontweight="bold", pad=24)
        ax.text(
            0,
            1.02,
            f"{name[-10:-8]}:{name[-8:-6]}  |  {m['duration']:.1f} s  |  {m['path'] / 100:.2f} m  |  "
            f"final distance to goal {m['final_distance']:.1f} cm",
            transform=ax.transAxes,
            fontsize=9,
            color=MUTED,
        )
        ax.set_aspect("equal")
        ax.set_xlim(-75, 505)
        ax.set_ylim(-165, 410)
        ax.set_xticks(range(0, 501, 100))
        ax.set_yticks(range(-100, 401, 100))
    for ax in axes[1]:
        ax.set_xlabel("x (cm)")
    for ax in axes[:, 0]:
        ax.set_ylabel("y (cm)")
    fig.legend(
        handles=[
            Line2D([], [], color=PATH_COLOR, linewidth=2, label="Logged odometry"),
            Line2D([], [], color=DETECTION_COLOR, marker="o", linestyle="", markersize=6, label="Sample with an IR detection"),
            Line2D([], [], color="#8a8a8a", linewidth=1.3, linestyle=(0, (5, 3)), label="Straight segments between goals"),
        ],
        loc="upper center",
        ncol=3,
        frameon=False,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965), h_pad=1.5, w_pad=1.5)
    fig.savefig(output, dpi=130)
    plt.close(fig)


def plot_force_profile(output):
    run = load_run(PROFILE_RUN)
    t = run.elapsed_s
    changes = t[run.goal.diff() > 0]
    detecting = run.num_obstacles > 0
    edges = np.flatnonzero(np.diff(np.r_[0, detecting.to_numpy().astype(int), 0]))

    fig, axes = plt.subplots(
        3, 1, figsize=(9.6, 7.4), sharex=True, gridspec_kw={"height_ratios": [1.25, 1, 1]}
    )
    for ax in axes:
        for first, last in zip(edges[::2], edges[1::2]):
            ax.axvspan(t[first], t[min(last, len(t) - 1)], color=DETECTION_COLOR, alpha=0.16, linewidth=0)
        for change in changes:
            ax.axvline(change, color="#a8a8a8", linewidth=1)
        ax.grid(axis="x", visible=False)

    force, speed, distance = axes
    force.plot(t, run.force, color=PATH_COLOR, linewidth=1.8)
    force.axhline(SATURATION_FORCE, color=MUTED, linewidth=1.3, linestyle=(0, (5, 3)), zorder=1.5)
    force.set_yscale("symlog", linthresh=1)
    force.set_ylim(0, 40000)
    force.set_yticks([0, 1, 10, 100, 1000, 10000], ["0", "1", "10", "100", "1,000", "10,000"])
    force.yaxis.set_minor_locator(matplotlib.ticker.NullLocator())
    force.set_title("Repulsive force magnitude (controller units, symmetric log scale)", loc="left", fontsize=10.5)

    speed.plot(t, run.v_linear, color=PATH_COLOR, linewidth=1.8)
    speed.set_ylim(0, 25)
    speed.set_title("Commanded linear speed (cm/s)", loc="left", fontsize=10.5)

    distance.plot(t, run.distance_cm, color=PATH_COLOR, linewidth=1.8)
    distance.set_ylim(0, 340)
    distance.set_title("Distance to the active goal (cm)", loc="left", fontsize=10.5)
    distance.set_xlabel("Elapsed time (s)")
    distance.set_xlim(0, t.iloc[-1])

    bounds = np.r_[0, changes, t.iloc[-1]]
    for i, middle in enumerate((bounds[:-1] + bounds[1:]) / 2):
        label = f"WP{i + 1}" if i < len(CIRCUIT) - 1 else "Final goal"
        distance.text(middle, 318, label, ha="center", va="center", fontsize=9)

    fig.legend(
        handles=[
            Patch(facecolor=DETECTION_COLOR, alpha=0.3, label="At least one IR detection"),
            Line2D([], [], color="#a8a8a8", linewidth=1, label="Change of active goal"),
            Line2D(
                [], [], color=MUTED, linewidth=1.3, linestyle=(0, (5, 3)),
                label=f"Repulsive weight reaches its 0.85 cap (force {SATURATION_FORCE:.2f})",
            ),
        ],
        loc="upper center",
        ncol=3,
        frameon=False,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965), h_pad=1.4)
    fig.savefig(output, dpi=130)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--table-only", action="store_true", help="print the metrics without writing the figures")
    args = parser.parse_args()

    print_table()
    if not args.table_only:
        for name, plot in (
            ("trajectories_20251113.png", plot_trajectories),
            ("force_profile_20251113.png", plot_force_profile),
        ):
            plot(OUTPUT_DIR / name)
            print(f"Wrote {OUTPUT_DIR / name}")


if __name__ == "__main__":
    main()
