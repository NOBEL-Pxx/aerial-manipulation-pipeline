"""P9.2: run the unified checker on labelled Task R trajectories."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import fra_lib as fl
import p7_core as pc
import p9_check as ck

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"


def main() -> None:
    runs = {}
    specs = [
        ("C2_2Hz_original_C", "C", "original"),
        ("C2_2Hz_smooth_C", "C", "smooth"),
        ("C2_2Hz_original_D", "D", "original"),
    ]
    for name, mode, ref_mode in specs:
        s = pc.simulate(mode, "fast_arm", duration=3.0, arm_mass_kg=0.55,
                        joint_freq_hz=2.0, phase=4.19, ref_mode=ref_mode)
        runs[name] = {
            "mode": mode, "ref_mode": ref_mode,
            "task_success": bool(s["task_success"]),
            "task_error": float(s["task_error"]),
            "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
            "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
            "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
            "checker": ck.check_log(s["_log"], contact_task=False, stride=1),
        }
    payload = {
        "stage": "P9.2",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "description": "Unified free-base + actual four-rotor allocation checker on Task R trajectories",
        "allocation_matrix": {
            "rows": ["sum_thrust_N", "Mx_body_Nm", "My_body_Nm", "Mz_body_Nm"],
            "A": fl.A_MIX.tolist(),
            "rotor_positions_m": fl.ROTOR_POS.tolist(),
            "rotor_spin": fl.ROTOR_SPIN.tolist(),
            "drag_k": fl.DRAG_K,
            "motor_min_max_N": [0.0, 20.0],
        },
        "constraints": {
            "joint_torque_Nm": 5.0,
            "joint_velocity_hard_rad_s": 8.0,
            "attitude_hard_deg": 15.0,
            "attitude_advisory_deg": 10.0,
            "base_y_max_m": 0.30,
            "wall_clearance_min_m": 0.005,
            "contact_force_max_N": 30.0,
            "allocation_residual_threshold": 1e-3,
        },
        "runs": runs,
        "interpretation": "Checker reports margins on sampled logs; a failed run is not an infeasibility proof.",
    }
    (OUT / "P9_2_CHECKER.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    for name, r in runs.items():
        print(name, r["task_success"], r["max_base_attitude_deg"], r["checker"]["margins"])


if __name__ == "__main__":
    main()
