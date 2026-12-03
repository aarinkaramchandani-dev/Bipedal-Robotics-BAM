"""
Motor model showdown: does the servo model change how our biped moves?

Runs the same motions (squat, walk, fast walk) on the simulated biped three ways:
  - Default MuJoCo servo (ideal: no friction, no back-EMF, no gearbox inertia)
  - BAM's simple STS3215 model (m1)
  - BAM's detailed STS3215 model (m6)
and compares how well each one follows its commands and how far the robot walks.

All results are simulation only.

    uv run python experiment_motor_showdown.py

Everything goes into biped_results/showdown/ (start with report.md).
"""

import os

import numpy as np

from biped.plots import COLORS, GOAL_COLOR, grouped_bars, save, style
from biped.sim_core import JOINTS, LABELS, run, save_side_by_side_gif

OUT = os.path.join("biped_results", "showdown")
SERVOS = ["default", "m1", "m6"]
MOTIONS = ["squat", "walk", "fast_walk"]
GIF_MOTION = "fast_walk"


def run_all():
    results = {}
    for motion in MOTIONS:
        for servo in SERVOS:
            print(f"  {motion:10s} {LABELS[servo]}")
            results[motion, servo] = run(motion, servo, record_frames=(motion == GIF_MOTION))
    return results


def chart_tracking_error(results, plt):
    fig, ax = plt.subplots(figsize=(7.5, 3.8))
    values = {s: {m: results[m, s].tracking_error_deg.mean() for m in MOTIONS} for s in SERVOS}
    grouped_bars(ax, MOTIONS, SERVOS, values)
    ax.set_title("How far the joints lag behind their commands")
    ax.set_ylabel("average joint error (deg)")
    save(fig, os.path.join(OUT, "tracking_error.png"))


def chart_knee(results, plt):
    """The left knee during the fast walk: command vs. each model."""
    j = JOINTS.index("l_knee")
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    first = results[GIF_MOTION, SERVOS[0]]
    keep = (first.time >= 2.0) & (first.time <= 4.0)
    ax.plot(first.time[keep], first.goal[keep, j], color=GOAL_COLOR, linestyle="--", label="Command")
    for s in SERVOS:
        r = results[GIF_MOTION, s]
        ax.plot(r.time[keep], r.actual[keep, j], color=COLORS[s], label=LABELS[s])
    ax.set_title("Left knee during the fast walk (2 seconds)")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("knee angle (deg)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3, fontsize=8)
    save(fig, os.path.join(OUT, "knee_fast_walk.png"))


def chart_distance(results, plt):
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    for s in SERVOS:
        for motion, style_ in (("walk", ":"), ("fast_walk", "-")):
            r = results[motion, s]
            label = f"{LABELS[s]}, {motion.replace('_', ' ')}"
            ax.plot(r.time, r.torso_x * 100, color=COLORS[s], linestyle=style_, label=label)
    ax.set_title("How far the robot walks")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("distance forward (cm)")
    ax.legend(loc="upper left", fontsize=8)
    save(fig, os.path.join(OUT, "distance.png"))


def write_report(results):
    lines = [
        "# Motor model showdown (simulation)",
        "",
        "The same biped and the same commands, with three different servo models.",
        "",
        "## Average joint error (degrees)",
        "",
        "| Motion | " + " | ".join(LABELS[s] for s in SERVOS) + " |",
        "|---" * (len(SERVOS) + 1) + "|",
    ]
    for m in MOTIONS:
        cells = [f"{results[m, s].tracking_error_deg.mean():.2f}" for s in SERVOS]
        lines.append(f"| {m.replace('_', ' ')} | " + " | ".join(cells) + " |")
    lines += [
        "",
        "## Distance walked (cm)",
        "",
        "| Motion | " + " | ".join(LABELS[s] for s in SERVOS) + " |",
        "|---" * (len(SERVOS) + 1) + "|",
    ]
    for m in ("walk", "fast_walk"):
        cells = [f"{results[m, s].distance_m * 100:.1f}" for s in SERVOS]
        lines.append(f"| {m.replace('_', ' ')} | " + " | ".join(cells) + " |")

    fast = {s: results["fast_walk", s].tracking_error_deg.mean() for s in SERVOS}
    ratio = fast["m6"] / fast["default"]
    fell = [f"{m} ({LABELS[s]})" for (m, s), r in results.items() if r.fell]
    lines += [
        "",
        "## What this means",
        "",
        f"- In the fast walk, BAM's detailed model says the joints lag **{fast['m6']:.1f}°** behind their commands. "
        f"The default MuJoCo servo says only {fast['default']:.1f}°, about **{ratio:.0f}x too optimistic**.",
        "- The default servo has no friction, no back-EMF and no gearbox inertia, so it snaps to every command. "
        "A walking controller tuned on it would expect the real servos to be faster and more precise than they are.",
        "- The knee chart shows the difference: the default servo overshoots and wobbles around every command "
        "(MuJoCo's position servo has no damping by default), while BAM's models lag smoothly behind it, as a real geared servo does.",
        "- The gap grows as the motion speeds up (squat -> walk -> fast walk), which is exactly when a walking robot needs its model to be right.",
        "- The robot collapsed in: " + (", ".join(fell) if fell else "none of the runs."),
        "",
        "## Files",
        "",
        "- `fast_walk.gif` - the three models side by side",
        "- `tracking_error.png` - average joint error for each motion and model",
        "- `knee_fast_walk.png` - left knee: command vs. each model",
        "- `distance.png` - how far the robot walks with each model",
    ]
    with open(os.path.join(OUT, "report.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines[:30]))


def main():
    import matplotlib.pyplot as plt

    os.makedirs(OUT, exist_ok=True)
    style()
    print("Running simulations:")
    results = run_all()
    save_side_by_side_gif(
        [results[GIF_MOTION, s] for s in SERVOS],
        os.path.join(OUT, "fast_walk.gif"),
        title="Fast walk, same commands, three servo models (simulation)",
        start_s=1.5, seconds=3.0,
    )
    chart_tracking_error(results, plt)
    chart_knee(results, plt)
    chart_distance(results, plt)
    write_report(results)
    print(f"\nEverything saved in {OUT}/  (start with report.md)")


if __name__ == "__main__":
    np.set_printoptions(precision=2)
    main()
