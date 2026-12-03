import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

with open("reports/G0_model_validation_v3.json", "r", encoding="utf-8") as f:
    j = json.load(f)

rot = j["rotor_actuator"]
st = rot["step_response"]
fb = j["freebase_joint"]

t = np.array(st["time_s"])
f = np.array(st["force_n"])
cmd = st["command_n"]
tau = float(rot["dynprm_s"][0])
analytic = cmd * (1.0 - np.exp(-t / tau))

fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.2), dpi=300)

ax = axes[0]
ax.plot(t * 1000, analytic, color="#9aa5b1", lw=1.6, label=f"analytic, tau={tau:.3f} s")
ax.plot(t * 1000, f, color="#1f6feb", lw=2.0, label="MuJoCo actuator_force")
ax.axvline(st["t63_s"] * 1000, color="#d1495b", ls="--", lw=1.0, label=f"t63={st['t63_s']*1000:.0f} ms")
ax.set_xlabel("time (ms)")
ax.set_ylabel("thrust per rotor (N)")
ax.set_title("A  First-order rotor step (cmd 2 N)", loc="left", fontsize=10)
ax.set_xlim(0, 300)
ax.set_ylim(0, 2.15)
ax.grid(alpha=0.25, lw=0.6)
ax.legend(fontsize=7.5, frameon=False, loc="lower right")

ax = axes[1]
sw = rot["saturation_sweep"]
c = np.array([s["command_n"] for s in sw])
fo = np.array([s["final_force_n"] for s in sw])
ax.plot([0, 6.2], [0, 6.2], color="#9aa5b1", lw=1.2, ls=":", label="ideal 1:1")
ax.plot(c, fo, "o-", color="#1f6feb", lw=2.0, ms=4.5, label="steady force")
ax.axhline(4.0, color="#d1495b", ls="--", lw=1.0, label="4 N limit")
ax.set_xlabel("command per rotor (N)")
ax.set_ylabel("steady force per rotor (N)")
ax.set_title("B  0-4 N actuator saturation", loc="left", fontsize=10)
ax.set_xlim(0, 6.3)
ax.set_ylim(0, 6.3)
ax.grid(alpha=0.25, lw=0.6)
ax.legend(fontsize=7.5, frameon=False, loc="upper left")

ax = axes[2]
tf = np.array(fb["time_s"])
eta = np.degrees(np.array(fb["eta_rad"]))
pitch = np.degrees(np.array(fb["base_pitch_rad"]))
ax.plot(tf, eta, color="#1f6feb", lw=2.0, label="joint angle eta")
ax.set_xlabel("time (s)")
ax.set_ylabel("joint angle (deg)", color="#1f6feb")
ax.tick_params(axis="y", colors="#1f6feb")
ax.set_ylim(-0.2, 1.35)
ax2 = ax.twinx()
ax2.plot(tf, pitch, color="#d1495b", lw=1.6, label="base pitch")
ax2.set_ylabel("base pitch (deg)", color="#d1495b")
ax2.tick_params(axis="y", colors="#d1495b")
ax2.set_ylim(-0.15, 0.03)
ax.set_title("C  Free-base joint reaction (no rotor, zero g)", loc="left", fontsize=10)
ax.grid(alpha=0.25, lw=0.6)
h1, l1 = ax.get_legend_handles_labels()
h2, l2 = ax2.get_legend_handles_labels()
ax.legend(h1 + h2, l1 + l2, fontsize=7.5, frameon=False, loc="lower right")

fig.suptitle("G0 v3 model checks: rotor actuator dynamics and free-base joint reaction", fontsize=11, x=0.01, ha="left")
fig.text(0.01, 0.005, "Rotor tau=0.05 s and 0-4 N range are ASSUMED_FOR_REIMPLEMENTATION, not paper values.", fontsize=7.5, color="#666666", ha="left")
fig.tight_layout(rect=[0, 0.03, 1, 0.94])
out = r"/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/R2_G0_ACTUATOR_FREEBASE.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
