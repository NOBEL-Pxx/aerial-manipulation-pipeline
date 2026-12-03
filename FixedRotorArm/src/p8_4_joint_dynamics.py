"""P8.4: free-base inverse-dynamics necessary-condition screen for C1/C2.

This is deliberately a screen, not a proof: the base is held at the hover pose
with zero base acceleration while the arm follows the reference. It asks what
base wrench the 6-DOF free base would need under that assumed motion.
"""
from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

import fra_lib as fl
import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

CONDITIONS = [
    {"id": "C1_030kg_2p0Hz", "mass": 0.30, "freq": 2.0, "phase": 0.0},
    {"id": "C2_055kg_2p0Hz", "mass": 0.55, "freq": 2.0, "phase": 4.19},
]


def screen(mass: float, freq: float, phase: float, samples: int = 240) -> dict:
    model = pc.load_no_wall_model()
    scale = mass / 0.55
    for body_name in ("arm_base", "l2"):
        bid = model.body(body_name).id
        model.body_mass[bid] *= scale
        model.body_inertia[bid] *= scale
    d = mujoco.MjData(model)
    d.qpos[:] = 0.0
    d.qpos[:3] = [0.0, -0.15, 1.60]
    d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    d.qvel[:] = 0.0
    d.qacc[:] = 0.0
    rows = []
    for t in np.linspace(0.0, 1.0 / freq, samples, endpoint=False):
        q, qd, qdd = pc.ref_fast_arm(float(t), freq, phase)
        d.qpos[7:10] = q
        d.qvel[6:9] = qd
        d.qacc[:] = 0.0
        d.qacc[6:9] = qdd
        mujoco.mj_inverse(model, d)
        wrench = np.asarray(d.qfrc_inverse[:6], float).copy()
        tau = np.asarray(d.qfrc_inverse[6:9], float).copy()
        rows.append({
            "t": float(t),
            "base_force_world_N": wrench[:3].tolist(),
            "base_moment_world_Nm": wrench[3:6].tolist(),
            "base_force_norm_N": float(np.linalg.norm(wrench[:3])),
            "base_moment_norm_Nm": float(np.linalg.norm(wrench[3:6])),
            "base_horizontal_force_norm_N": float(np.linalg.norm(wrench[:2])),
            "joint_tau_Nm": tau.tolist(),
            "joint_tau_max_abs_Nm": float(np.max(np.abs(tau))),
        })
    max_force = max(r["base_force_norm_N"] for r in rows)
    max_moment = max(r["base_moment_norm_Nm"] for r in rows)
    max_horizontal = max(r["base_horizontal_force_norm_N"] for r in rows)
    max_tau = max(r["joint_tau_max_abs_Nm"] for r in rows)
    total_capacity = 4.0 * fl.THRUST_MAX
    return {
        "assumption": "6-DOF free base, hover pose and zero base acceleration; arm reference exact",
        "samples": samples,
        "max_base_force_norm_N": max_force,
        "max_base_moment_norm_Nm": max_moment,
        "max_base_horizontal_force_norm_N": max_horizontal,
        "max_joint_tau_abs_Nm": max_tau,
        "force_capacity_N": total_capacity,
        "moment_capacity_Nm": fl.M_DES_MAX_NM,
        "tau_limit_Nm": fl.TAU_MAX,
        "force_screen_pass": bool(max_force <= total_capacity + 1e-9),
        "moment_screen_pass": bool(max_moment <= fl.M_DES_MAX_NM + 1e-9),
        "tau_screen_pass": bool(max_tau <= fl.TAU_MAX + 1e-9),
        "necessary_screen_pass": bool(max_force <= total_capacity + 1e-9
                                       and max_moment <= fl.M_DES_MAX_NM + 1e-9
                                       and max_tau <= fl.TAU_MAX + 1e-9),
        "not_claimed": "screen pass is not a proof of feasibility; screen fail only under the assumed hover base",
        "rows": rows,
    }


def main() -> None:
    payload = {
        "description": "P8.4 free-base inverse-dynamics necessary-condition screen",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "conditions": [],
    }
    for cond in CONDITIONS:
        out = {"condition": cond, **screen(cond["mass"], cond["freq"], cond["phase"])}
        payload["conditions"].append(out)
        print(cond["id"], out["necessary_screen_pass"], round(out["max_base_force_norm_N"], 2),
              round(out["max_base_moment_norm_Nm"], 2), round(out["max_joint_tau_abs_Nm"], 2))
    (OUT / "P8_4_JOINT_DYNAMICS_SCREEN.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
