"""P7.1: high-frequency reference realizability audit (MuJoCo prototype only)."""
from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import lsq_linear

import fra_lib as fl
import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

CONDITIONS = [
    {"id": "C1_030kg_2p0Hz", "arm_mass_kg": 0.30, "freq_hz": 2.0, "phase_rad": 0.0},
    {"id": "C2_055kg_2p0Hz", "arm_mass_kg": 0.55, "freq_hz": 2.0, "phase_rad": 4.19},
    {"id": "C3_080kg_2p0Hz", "arm_mass_kg": 0.80, "freq_hz": 2.0, "phase_rad": 0.0},
    {"id": "C4_065kg_2p5Hz_holdout", "arm_mass_kg": 0.65, "freq_hz": 2.5, "phase_rad": 0.7},
    {"id": "C5_055kg_3p0Hz", "arm_mass_kg": 0.55, "freq_hz": 3.0, "phase_rad": 2.09},
]

A6 = np.vstack([
    np.zeros(4),                 # Fx: fixed-level rotors have no horizontal force
    np.zeros(4),                 # Fy
    np.ones(4),                   # Fz
    fl.ROTOR_POS[:, 1],           # Mx
    -fl.ROTOR_POS[:, 0],          # My
    fl.DRAG_K * fl.ROTOR_SPIN,    # Mz
])


def inverse_wrench_and_tau(freq: float, phase: float, arm_mass_kg: float,
                           samples: int = 240) -> dict:
    model = pc.load_no_wall_model()
    scale = arm_mass_kg / 0.55
    for body_name in ("arm_base", "l2"):
        bid = model.body(body_name).id
        model.body_mass[bid] *= scale
        model.body_inertia[bid] *= scale
    d = mujoco.MjData(model)
    d.qpos[:] = 0.0
    d.qpos[0:3] = [0.0, -0.15, 1.60]
    d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    d.qvel[:] = 0.0
    d.qacc[:] = 0.0
    rows = []
    for t in np.linspace(0.0, 1.0 / freq, samples, endpoint=False):
        q, qd, qdd = pc.ref_fast_arm(float(t), freq, phase)
        d.qpos[7:10] = q
        d.qvel[6:9] = qd
        d.qacc[6:9] = qdd
        mujoco.mj_inverse(model, d)
        wrench = np.asarray(d.qfrc_inverse[:6], float).copy()
        tau = np.asarray(d.qfrc_inverse[6:9], float).copy()
        # Constrained rotor allocation for vertical force + body moment subset.
        A4 = A6[2:, :]
        b = np.array([wrench[2], wrench[3], wrench[4], wrench[5]], float)
        sol = lsq_linear(A4, b, bounds=(0.0, fl.THRUST_MAX), lsmr_tol="auto")
        rows.append({
            "t": float(t), "wrench": wrench.tolist(), "tau": tau.tolist(),
            "tau_max_abs": float(np.max(np.abs(tau))),
            "force_norm": float(np.linalg.norm(wrench[:3])),
            "moment_norm": float(np.linalg.norm(wrench[3:])),
            "horizontal_force_norm": float(np.linalg.norm(wrench[:2])),
            "alloc_residual": float(np.linalg.norm(A4 @ sol.x - b)),
            "alloc_thrust_sum": float(np.sum(sol.x)),
            "alloc_max_thrust": float(np.max(sol.x)),
        })
    return {
        "samples": samples,
        "max_force_norm_N": float(max(r["force_norm"] for r in rows)),
        "max_moment_norm_Nm": float(max(r["moment_norm"] for r in rows)),
        "max_horizontal_force_norm_N": float(max(r["horizontal_force_norm"] for r in rows)),
        "max_joint_tau_abs_Nm": float(max(r["tau_max_abs"] for r in rows)),
        "tau_limit_Nm": fl.TAU_MAX,
        "tau_limit_violation": bool(any(r["tau_max_abs"] > fl.TAU_MAX + 1e-9 for r in rows)),
        "max_alloc_residual_N_or_Nm": float(max(r["alloc_residual"] for r in rows)),
        "alloc_thrust_sum_max_N": float(max(r["alloc_thrust_sum"] for r in rows)),
        "force_capacity_N": 4.0 * fl.THRUST_MAX,
        "force_capacity_ratio": float(max(r["force_norm"] for r in rows) / (4.0 * fl.THRUST_MAX)),
        "samples_rows": rows,
    }


def main() -> None:
    results = []
    for c in CONDITIONS:
        ref = pc.reference_metrics(c["freq_hz"], c["phase_rad"])
        inv = inverse_wrench_and_tau(c["freq_hz"], c["phase_rad"], c["arm_mass_kg"])
        actual = []
        for mode in "ABCD":
            r = pc.simulate(mode, "fast_arm", duration=3.0, arm_mass_kg=c["arm_mass_kg"],
                            joint_freq_hz=c["freq_hz"], phase=c["phase_rad"], collect_log=True)
            actual.append({k: v for k, v in r.items() if k != "_log"})
        results.append({
            "condition_id": c["id"], "arm_mass_kg": c["arm_mass_kg"],
            "joint_freq_hz": c["freq_hz"], "phase_rad": c["phase_rad"],
            "reference": ref, "inverse": {k: v for k, v in inv.items() if k != "samples_rows"},
            "actual": actual,
        })
        print(c["id"], "done", flush=True)

    # Aggregate necessary-condition classification, not a task-infeasibility proof.
    for r in results:
        inv_ok = not r["inverse"]["tau_limit_violation"]
        vel_ok = not r["reference"]["necessary_qvel_violation"]
        r["necessary_conditions_ok"] = bool(inv_ok and vel_ok)
        r["reference_violation_reasons"] = []
        if r["reference"]["necessary_qvel_violation"]:
            r["reference_violation_reasons"].append("reference peak joint speed exceeds 8 rad/s")
        if r["inverse"]["tau_limit_violation"]:
            r["reference_violation_reasons"].append("inverse joint torque exceeds 5 Nm at some reference state")
        if r["inverse"]["max_alloc_residual_N_or_Nm"] > 1e-6:
            r["reference_violation_reasons"].append("fixed-level rotor allocation leaves nonzero wrench residual")

    out = {
        "stage": "P7.1_reference_realizability",
        "contract": "Frozen MuJoCo model; reference audit; no new controller; no PX4 native result.",
        "conditions": results,
        "boundary": [
            "A necessary-condition violation is not proof that every other trajectory is infeasible.",
            "The inverse wrench is a prototype diagnostic under a fixed base/attitude assumption; it is not a full flight-controller feasibility proof.",
            "No PX4/Gazebo native baseline was used for these numbers.",
        ],
    }
    (OUT / "P7_REFERENCE_REALIZABILITY.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
