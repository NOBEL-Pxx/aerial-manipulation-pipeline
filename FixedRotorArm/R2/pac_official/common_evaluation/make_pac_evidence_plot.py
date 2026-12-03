"""Plot the official PAC Example 4 closed-loop contact evidence."""
from __future__ import annotations

import pickle
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PKL = ROOT / "original_runs" / "run_02_example4_status" / "logs" / "APhI_20261128_170554.pkl"
OUT = HERE / "PAC_EXAMPLE4_CONTACT_EVIDENCE.png"
WALL_FACE = 2.95
THRESHOLD = 0.1

with PKL.open("rb") as f:
    data = pickle.load(f)

t = np.asarray(data["times"])
pos = np.asarray(data["actual_states"]["position"])
imp = np.asarray(data["actual_states"]["impedance_position"])
f = np.asarray(data["actual_states"]["contact_forces"])
rotors = np.asarray(data["actual_states"]["rotor_forces"])
ref = np.asarray(data["references"]["position"])
norm = np.linalg.norm(f, axis=1)
idx = np.flatnonzero(norm > THRESHOLD)
onset, release = t[idx[0]], t[idx[-1]]
cfg = data["robot_config"]
fmin, fmax = cfg["c_f"] * cfg["w_min"] ** 2, cfg["c_f"] * cfg["w_max"] ** 2

fig, axs = plt.subplots(2, 2, figsize=(13.5, 8.0), constrained_layout=True)
ax = axs[0, 0]
ax.axvspan(onset, release, color="#f2c6a0", alpha=0.45, lw=0, label="contact window")
ax.plot(t, ref[:, 0], color="#555555", ls="--", lw=1.4, label="reference x")
ax.plot(t, pos[:, 0], color="#0b6e99", lw=2.0, label="end-effector x")
ax.axhline(WALL_FACE, color="#b23a2b", ls=":", lw=1.4, label="wall face x=2.95 m")
ax.axvline(onset, color="#8c4b1f", lw=1.0)
ax.axvline(release, color="#8c4b1f", lw=1.0)
ax.set_xlim(0, 15)
ax.set_ylim(0.5, 4.0)
ax.set_xlabel("time [s]")
ax.set_ylabel("x position [m]")
ax.set_title("(a) Reference enters the wall; end-effector stops at the surface")
ax.grid(alpha=0.25)
ax.legend(loc="upper right", fontsize=8, framealpha=0.9)

ax = axs[0, 1]
ax.axvspan(onset, release, color="#f2c6a0", alpha=0.45, lw=0)
ax.plot(t, -f[:, 0], color="#a33a2b", lw=1.6, label="normal contact force")
ax.axhline(THRESHOLD, color="#555555", ls="--", lw=1.0, label="0.1 N detection")
ax.annotate(f"peak {-f[:,0].min():.2f} N\nat {t[int(norm.argmax())]:.3f} s",
            xy=(t[int(norm.argmax())], -f[:, 0].min()),
            xytext=(7.6, 11.2), fontsize=9,
            arrowprops=dict(arrowstyle="->", lw=0.8))
ax.annotate(f"steady {norm[(t>=8.5)&(t<10)].mean():.2f} N",
            xy=(9.2, 5.57), xytext=(10.6, 8.2), fontsize=9,
            arrowprops=dict(arrowstyle="->", lw=0.8))
ax.set_xlim(0, 15)
ax.set_ylim(-0.5, 13.0)
ax.set_xlabel("time [s]")
ax.set_ylabel("$-f_{c,x}$ [N]")
ax.set_title("(b) Contact force: impact, hold, release")
ax.grid(alpha=0.25)
ax.legend(loc="upper left", fontsize=8, framealpha=0.9)

ax = axs[1, 0]
ax.axvspan(onset, release, color="#f2c6a0", alpha=0.45, lw=0)
ax.plot(t, imp[:, 0], color="#2c7a4b", lw=1.8, label="impedance state $\\delta_x$")
res = pos[:, 0] - imp[:, 0] - ref[:, 0]
ax.plot(t, res, color="#444444", lw=1.2, label="PAC residual $p_x-\\delta_x-p_{r,x}$")
ax.axhline(0, color="#999999", lw=0.8)
ax.set_xlim(0, 15)
ax.set_ylim(-3.2, 1.5)
ax.set_xlabel("time [s]")
ax.set_ylabel("displacement [m]")
ax.set_title("(c) Impedance state absorbs blocked reference motion")
ax.grid(alpha=0.25)
ax.legend(loc="lower right", fontsize=8, framealpha=0.9)

ax = axs[1, 1]
ax.axvspan(onset, release, color="#f2c6a0", alpha=0.45, lw=0)
for i in range(rotors.shape[1]):
    ax.plot(t, rotors[:, i], lw=1.0, alpha=0.85, label=f"rotor {i+1}")
ax.axhline(fmin, color="#b23a2b", ls="--", lw=1.0, label="lower limit")
ax.axhline(fmax, color="#b23a2b", ls="--", lw=1.0, label="upper limit")
ax.set_xlim(0, 15)
ax.set_ylim(0, 12.5)
ax.set_xlabel("time [s]")
ax.set_ylabel("rotor thrust [N]")
ax.set_title("(d) Rotor thrusts stay inside actuator limits")
ax.grid(alpha=0.25)
ax.legend(loc="upper left", ncol=2, fontsize=7, framealpha=0.9)

fig.suptitle("PAC official Example 4: contact-hold-release, 15 s MuJoCo run", fontsize=13)
fig.savefig(OUT, dpi=220, facecolor="white")
print(OUT)
