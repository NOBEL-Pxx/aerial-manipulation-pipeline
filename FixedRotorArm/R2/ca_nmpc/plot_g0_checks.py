import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

R2 = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\R2"
JSON_PATH = os.path.join(R2, "ca_nmpc", "reports", "G0_model_validation_v2.json")
OUT_PATH = os.path.join(R2, "R2_G0_MODEL_CHECKS.png")

with open(JSON_PATH, "r", encoding="utf-8") as f:
    d = json.load(f)

fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6), dpi=160)
fig.suptitle("CA-NMPC G0 model checks (G0_ADVANCED_PARTIAL)", fontsize=13, fontweight="bold")

# Panel 1: hover rotor thrust distribution
hover = d["rotor"]
front = hover["hover_front_rotor_n"]
rear = hover["hover_rear_rotor_n"]
forces = np.array([front, rear, rear, front])
labels = [f"R{i+1}" for i in range(len(forces))]
ax = axes[0]
colors = ["#4472C4"] * len(forces)
bars = ax.bar(labels, forces, color=colors, width=0.55)
ax.axhline(forces.mean(), color="#7F7F7F", ls=":", lw=1.0, label=f"Mean = {forces.mean():.5f} N")
for b, v in zip(bars, forces):
    ax.text(b.get_x() + b.get_width()/2, v + 0.0015, f"{v:.4f}", ha="center", va="bottom", fontsize=7.5, rotation=90)
ax.set_ylim(2.00, 2.06)
ax.set_ylabel("Rotor thrust (N)")
ax.set_title("Hover trim: per-rotor thrust")
ax.legend(loc="lower right", fontsize=7.5, frameon=False)
ax.grid(axis="y", alpha=0.3)
ax.text(0.02, 0.97,
        f"sum = {hover['hover_total_force_n']:.5f} N\nweight = {hover['hover_weight_n']:.5f} N\nqacc lin = {hover['hover_qacc_linear_norm']:.2e} m/s$^2$\nqacc ang = {hover['hover_qacc_angular_norm']:.2e} rad/s$^2$\ndrift 0.1 s = {hover['hover_0p1s']['z_drift_m']:.1f} m",
        transform=ax.transAxes, fontsize=7.3, va="top",
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#BFBFBF", alpha=0.95))

# Panel 2: joint step response
joint = d["joint"]
t = np.array(joint["time_s"], dtype=float)
angle = np.array(joint["eta_rad"], dtype=float)
target = float(joint["target_rad"])
ax = axes[1]
ax.plot(t, angle, color="#2E75B6", lw=1.6, label="MuJoCo joint angle")
ax.axhline(target, color="#C00000", ls="--", lw=1.2, label=f"Target = {target:.3f} rad")
ax.set_ylim(-0.0005, 0.0215)
ax.set_xlabel("Time (s)")
ax.set_ylabel("Joint angle (rad)")
ax.set_title("Joint Eq (6) step response (base welded)")
ax.grid(alpha=0.3)
ax.legend(loc="lower left", fontsize=7.5, frameon=False)
ax.text(0.98, 0.02,
        f"final = {joint['final_eta_rad']:.9f} rad\nmax |err| = {joint['max_abs_error_vs_analytic_rad']:.3e} rad ({np.degrees(joint['max_abs_error_vs_analytic_rad']):.4f} deg)\nRMS = {joint['rms_error_vs_analytic_rad']:.3e} rad\nmax torque = {joint['max_tau_nm']:.3e} N m",
        transform=ax.transAxes, fontsize=7.3, va="bottom", ha="right",
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#BFBFBF", alpha=0.95))

# Panel 3: contact normal force vs penetration
contact = d["contact"]
pen_mm = np.array(contact["penetration_m"], dtype=float) * 1000.0
fn = np.array(contact["normal_force_n"], dtype=float)
ax = axes[2]
ax.plot(pen_mm, fn, "o-", color="#548235", lw=1.6, ms=5)
for x, y in zip(pen_mm, fn):
    ax.annotate(f"{y:.3f}", (x, y), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=7.5)
ax.set_ylim(0, 36)
ax.set_xlabel("Nominal penetration (mm)")
ax.set_ylabel("Normal contact force (N)")
ax.set_title("Wall contact: force vs penetration")
ax.grid(alpha=0.3)
ax.text(0.02, 0.97,
        f"ncon = {contact['ncon_at_1mm']} at 1 mm\nfriction at +y 0.1 m/s:\n$f_y$ = {contact['friction_world'][1]:.4f} N\n$f_z$ = {contact['friction_world'][2]:.4f} N",
        transform=ax.transAxes, fontsize=7.3, va="top",
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#BFBFBF", alpha=0.95))

fig.tight_layout(rect=[0, 0, 1, 0.93])
fig.savefig(OUT_PATH, dpi=160, bbox_inches="tight")
print("WROTE", OUT_PATH)
