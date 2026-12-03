"""Figure: task termination, controller convergence and physical contact, one timeline.

Two runs of the same mission, differing only in whether the guarded branch
re-anchors the setpoint to the body every frame (deployed) or freezes it at the
refusal point (fixed anchor).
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
    "font.size": 8,
    "axes.linewidth": 0.6,
    "xtick.major.width": 0.6,
    "ytick.major.width": 0.6,
    "legend.frameon": False,
})

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results")
HERE = Path(__file__).resolve().parent
CASES = {
    "deployed (re-anchored)": ROOT / "stop_margin_audit_20261119" / "baseline",
    "fixed anchor": ROOT / "fixed_anchor_audit_20261120" / "fixed_anchor",
}
STYLE = {"deployed (re-anchored)": dict(color="#a51c30", ls="-"),
         "fixed anchor": dict(color="#1b4f72", ls="-")}


def load(d):
    rows = [json.loads(x) for x in (d / "global_frames.jsonl").read_text(encoding="utf-8").splitlines()]
    fr = np.array([r["frame"] for r in rows])
    sp = np.array([np.linalg.norm(r["velocity"]) for r in rows])
    ct = np.array([r["contact_frames"] for r in rows])
    halt = None
    for i, r in enumerate(rows):
        if r["phase"] == "post_halt_settle":
            halt = r["frame"]
            break
    first = fr[ct > 0][0] if (ct > 0).any() else None
    return fr, sp, ct, halt, first


fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.0, 2.35), gridspec_kw={"width_ratios": [3.0, 1.0]})
out = {}
for name, d in CASES.items():
    fr, sp, ct, halt, first = load(d)
    ax1.plot(fr, sp, lw=1.0, label=name, **STYLE[name])
    ax2.step(fr, ct, where="post", lw=1.0, **STYLE[name])
    out[name] = dict(halt=int(halt) if halt else None,
                     first_contact=int(first) if first else None,
                     contact_frames=int(ct[-1]),
                     speed_at_halt=float(sp[fr == halt][0]) if halt else None,
                     speed_end=float(sp[-1]),
                     frames_above_0p1_speed=int((sp[fr > (halt or 0)] > 0.1).sum()))

deployed = load(CASES["deployed (re-anchored)"])[3]
first_contact = load(CASES["deployed (re-anchored)"])[4]
ax1.axvline(deployed, color="0.35", lw=0.7, ls=":")
ax1.axvline(first_contact, color="#a51c30", lw=0.7, ls="--")
ax1.text(deployed - 8, 0.535, "mission halt", ha="right", fontsize=7, color="0.25")
ax1.text(first_contact + 6, 0.535, "first contact", ha="left", fontsize=7, color="#a51c30")
ax1.set_xlim(3400, 4016)
ax1.set_ylim(0, 0.60)
ax1.set_xlabel("global frame (60 Hz)")
ax1.set_ylabel("body speed (m/s)")
ax1.legend(loc="upper right", fontsize=7, handlelength=1.2)
ax1.set_title("(a) one mission, two stop policies", fontsize=8)

ax2.set_xlim(3400, 4016)
ax2.set_ylim(-12, 300)
ax2.set_xlabel("global frame")
ax2.set_ylabel("contact poll frames")
ax2.set_title("(b) contact count", fontsize=8)
ax2.annotate(f"{int(np.max(load(CASES['deployed (re-anchored)'])[2]))}",
             xy=(3960, 272), xytext=(3700, 250), fontsize=7, color="#a51c30",
             arrowprops=dict(arrowstyle="-", lw=0.6, color="#a51c30"))
ax2.annotate("0", xy=(3900, 4), fontsize=7, color="#1b4f72")

fig.tight_layout(pad=0.3)
fig.savefig(HERE / "fig9_stop_events.pdf", bbox_inches="tight")
print(json.dumps(out, indent=1))
