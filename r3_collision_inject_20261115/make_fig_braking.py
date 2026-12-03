"""Compact single-column boundary figure: fifteen refusal cells against the fitted law.

Colouring reads the fixed-window verdict under the controller-derived bounds
(eps_recalibration_20261120/validation.json): a cell is open only if it never touched
and ended inside both bounds at the 15 s deadline, which is Def. 2 and not the
exit-on-threshold read the earlier version plotted.
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "DejaVu Serif"],
    "font.size": 6.5,
    "axes.linewidth": 0.5,
    "xtick.major.width": 0.5,
    "ytick.major.width": 0.5,
    "legend.frameon": False,
    "axes.titlesize": 7,
    "axes.labelsize": 6.5,
})

HERE = Path(__file__).resolve().parent
RES = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results")
GEO = json.loads((RES / "braking_boundary_15cells_20261120" / "table.json").read_text(encoding="utf-8"))
VAL = json.loads((RES / "eps_recalibration_20261120" / "validation.json").read_text(encoding="utf-8"))
VERDICT = {r["cell"]: r for r in VAL["cells"]}

v = np.linspace(0.30, 0.88, 200)
c = 0.47 * v + v ** 2 / 5.7

fig, ax = plt.subplots(figsize=(3.35, 2.05))
ax.fill_between(v, 0.2505 + c, 0.3094 + c, color="#f2e6c8", lw=0, zorder=0)
for r, ls, lab in ((0.2505, "-", "inscribed 0.2505"),
                   (0.285, ":", None),
                   (0.3094, "--", "half-diagonal 0.3094")):
    ax.plot(v, r + c, color="0.25", lw=0.7, ls=ls, zorder=1, label=lab)

green = red = 0
for row in GEO:
    x, y = row["approach_speed_m_s"], row["refusal_center_m"]
    verdict = VERDICT.get(row["cell"])
    touched = verdict is not None and verdict["contact_frames"] > 0
    if touched:
        ax.plot(x, y, "o", ms=3.0, mfc="#a51c30", mec="#a51c30", zorder=3)
    elif verdict is not None and verdict["certified"]:
        ax.plot(x, y, "s", ms=3.2, mfc="none", mec="#1b6b3a", mew=0.8, zorder=3)
        green += 1
    else:
        ax.plot(x, y, "s", ms=3.2, mfc="none", mec="#a51c30", mew=0.8, zorder=3)
        red += 1

ax.annotate("36 mm above the law,\nstill touches", xy=(0.7713, 0.7713),
            xytext=(0.60, 0.84), fontsize=5.6, color="0.2",
            arrowprops=dict(arrowstyle="-", lw=0.5, color="0.3"))
ax.set_xlim(0.30, 0.88)
ax.set_ylim(0.36, 1.02)
ax.set_xlabel("approach speed at refusal (m/s)")
ax.set_ylabel("centre distance at refusal (m)")
ax.set_title("fifteen refused cells, two outcomes", fontsize=6.8, pad=2)
fig.tight_layout(pad=0.2)
fig.savefig(HERE / "fig10_braking_cells.pdf", bbox_inches="tight")
print("ok", len(GEO), "cells; green", green, "red", red,
      "touched", len(GEO) - green - red)
