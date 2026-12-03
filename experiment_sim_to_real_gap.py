"""
Sim-to-real gap test: which simulation best predicts the "real" robot?

We don't have our robot yet, so the "real robot" here is a SIMULATED STAND-IN:
the same biped with servos that behave like worn real ones (BAM's m6 model with
40% more friction and an 8% weaker motor, see servo_models.py). It is the same
trick as the Week 8 fake arm. No hardware data is used.

Each simulation (default MuJoCo servo, BAM m1, BAM m6) is given the same
commands as the stand-in, and we measure how far its joints and walking
distance are from what the stand-in did. That difference is the sim-to-real gap.

    uv run python experiment_sim_to_real_gap.py

Everything goes into biped_results/sim_to_real/ (start with report.md).
When real recordings exist, robot_compare.py does the same comparison on them.
"""

import os

import numpy as np

from biped.plots import COLORS, GOAL_COLOR, grouped_bars, save, style
from biped.sim_core import JOINTS, LABELS, run, save_side_by_side_gif

OUT = os.path.join("biped_results", "sim_to_real")
SIMS = ["default", "m1", "m6"]
REAL = "standin"
MOTIONS = ["squat", "step_in_place", "walk", "fast_walk"]
GIF_MOTION = "fast_walk"


def joint_gap_deg(sim, real):
    """Average |sim angle - real angle| over all joints and time [deg]."""
    return float(np.mean(np.abs(sim.actual - real.actual)))


def run_all():
    results = {}
    for motion in MOTIONS:
        for servo in [REAL] + SIMS:
            print(f"  {motion:14s} {LABELS[servo]}")
            results[motion, servo] = run(motion, servo, record_frames=(motion == GIF_MOTION))
    return results


def chart_gap(results, plt):
    fig, ax = plt.subplots(figsize=(7.5, 3.8))
    values = {s: {m: joint_gap_deg(results[m, s], results[m, REAL]) for m in MOTIONS} for s in SIMS}
    grouped_bars(ax, MOTIONS, SIMS, values, fmt="{:.2f}")
    ax.set_title("Sim-to-real gap: how far each sim is from the stand-in robot")
    ax.set_ylabel("average joint difference (deg)")
    save(fig, os.path.join(OUT, "gap_per_motion.png"))


def chart_knee(results, plt):
    j = JOINTS.index("l_knee")
    real = results[GIF_MOTION, REAL]
    keep = (real.time >= 2.0) & (real.time <= 3.0)
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    ax.plot(real.time[keep], real.goal[keep, j], color=GOAL_COLOR, linestyle="--", label="Command")
    for s in SIMS:
        r = results[GIF_MOTION, s]
        ax.plot(r.time[keep], r.actual[keep, j], color=COLORS[s], label=LABELS[s])
    ax.plot(real.time[keep], real.actual[keep, j], color=COLORS[REAL], linewidth=3,
            label=LABELS[REAL], zorder=5)
    ax.set_title("Left knee, fast walk: which sim follows the stand-in robot?")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("knee angle (deg)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3, fontsize=8)
    save(fig, os.path.join(OUT, "knee_vs_standin.png"))


def write_report(results):
    head = "| Motion | " + " | ".join(LABELS[s] for s in SIMS) + " |"
    rule = "|---" * (len(SIMS) + 1) + "|"
    lines = [
        "# Sim-to-real gap test (simulation)",
        "",
        "The \"real robot\" is a **simulated stand-in** (BAM m6 with worn-servo changes), not hardware.",
        "",
        "## Average joint difference from the stand-in (degrees)",
        "",
        head,
        rule,
    ]
    for m in MOTIONS:
        cells = [f"{joint_gap_deg(results[m, s], results[m, REAL]):.2f}" for s in SIMS]
        lines.append(f"| {m.replace('_', ' ')} | " + " | ".join(cells) + " |")
    lines += ["", "## Distance walked (cm)", "",
              "| Motion | " + LABELS[REAL] + " | " + " | ".join(LABELS[s] for s in SIMS) + " |",
              "|---" * (len(SIMS) + 2) + "|"]
    for m in ("walk", "fast_walk"):
        real_d = results[m, REAL].distance_m * 100
        cells = []
        for s in SIMS:
            d = results[m, s].distance_m * 100
            cells.append(f"{d:.1f} ({(d - real_d) / real_d * 100:+.1f}%)")
        lines.append(f"| {m.replace('_', ' ')} | {real_d:.1f} | " + " | ".join(cells) + " |")

    fast = {s: joint_gap_deg(results["fast_walk", s], results["fast_walk", REAL]) for s in SIMS}
    real_d = results["fast_walk", REAL].distance_m
    dist_err = {s: abs(results["fast_walk", s].distance_m - real_d) / real_d * 100 for s in SIMS}
    lines += [
        "",
        "## What this means",
        "",
        f"- In the fast walk, the default MuJoCo sim is off from the stand-in robot by **{fast['default']:.1f}°** on average. "
        f"BAM's detailed model is off by only **{fast['m6']:.2f}°**, about **{fast['default'] / fast['m6']:.0f}x closer**.",
        "- BAM's model still isn't perfect, because the stand-in's servos are more worn than BAM's model assumes. "
        "This is the gap that fitting our own model (bam_pipeline.py) on real recordings is meant to close.",
        f"- The default sim also got the fast-walk distance wrong by {dist_err['default']:.0f}%, "
        f"while BAM m6 was within {dist_err['m6']:.0f}%.",
        "- Takeaway for the team: train or tune walking in a sim with BAM servos, not the default ones. "
        "Otherwise the real robot's joints will lag behind and drift from what the sim promised.",
        "",
        "## Files",
        "",
        "- `fast_walk.gif` - stand-in robot vs. default sim vs. BAM m6",
        "- `gap_per_motion.png` - sim-to-real gap for each motion and sim",
        "- `knee_vs_standin.png` - left knee: each sim vs. the stand-in robot",
    ]
    with open(os.path.join(OUT, "report.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines[:32]))


def main():
    import matplotlib.pyplot as plt

    os.makedirs(OUT, exist_ok=True)
    style()
    print("Running simulations:")
    results = run_all()
    save_side_by_side_gif(
        [results[GIF_MOTION, s] for s in (REAL, "default", "m6")],
        os.path.join(OUT, "fast_walk.gif"),
        title="Fast walk: stand-in 'real' robot vs. two simulations (all simulated)",
        start_s=1.5, seconds=3.0,
    )
    chart_gap(results, plt)
    chart_knee(results, plt)
    write_report(results)
    print(f"\nEverything saved in {OUT}/  (start with report.md)")


if __name__ == "__main__":
    main()
