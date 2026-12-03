"""
One chart style for every biped figure, so they read as a set.

Colors follow the servo model, never its rank. The three simulated models use
the first three slots of a colorblind-checked palette; the stand-in "real"
servo is drawn in dark ink as the reference everything is compared to.
"""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from biped.sim_core import LABELS  # noqa: E402

COLORS = {
    "default": "#257de0",  # blue
    "m1": "#f47230",       # orange
    "m6": "#00b894",       # aqua
    "standin": "#191919",  # ink: the reference
}
GOAL_COLOR = "#9c9c9c"
TEXT = "#191919"
MUTED = "#666666"
GRID = "#e6e6e6"


def style():
    plt.rcParams.update({
        "figure.dpi": 130,
        "font.size": 10,
        "axes.edgecolor": GRID,
        "axes.labelcolor": MUTED,
        "axes.titlesize": 12,
        "axes.titleweight": "bold",
        "axes.titlecolor": TEXT,
        "axes.titlelocation": "left",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": GRID,
        "grid.linewidth": 0.8,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "legend.frameon": False,
        "lines.linewidth": 2,
    })


def grouped_bars(ax, groups, series, values, unit="°", fmt="{:.1f}"):
    """Bars grouped by `groups`, one bar per servo in `series`. values[s][g]."""
    n = len(series)
    width = 0.8 / n
    x = np.arange(len(groups))
    for i, s in enumerate(series):
        v = np.array([values[s][g] for g in groups])
        pos = x - 0.4 + width * (i + 0.5)
        ax.bar(pos, v, width - 0.02, color=COLORS[s], label=LABELS[s], zorder=2)
        for px, pv in zip(pos, v):
            ax.text(px, pv, fmt.format(pv) + unit, ha="center", va="bottom", fontsize=8, color=TEXT)
    ax.set_xticks(x, [g.replace("_", " ") for g in groups])
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper left")


def save(fig, path):
    fig.tight_layout()
    fig.savefig(path, facecolor="white")
    plt.close(fig)
