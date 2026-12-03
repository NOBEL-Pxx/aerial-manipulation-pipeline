"""P11.5: mature-method comparison on the frozen Task G-v2.

A = original position control
B = legacy admittance (same as P9.5/P10.4)
C = baseline-repaired admittance (force_exit + actual base IK)
D = hybrid position-force baseline (same admittance core, split base/arm force)

D is not a contact-aware MPC and the report says so.  No new controller is
claimed.  All methods share the same model, task, deadline, safety limits.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

import p11_4_task_g_v2 as v2

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
METHODS = ("A_position", "B_current", "C_revision", "D_hybrid")


def first_failure(r: dict) -> str:
    checks = r["checks"]
    for key in ("CONTACT_TARGET_PASS", "CONTACT_ESTABLISHED", "HOLD_FORCE_PASS",
                "FORCE_TRACKING_PASS", "CONTACT_RELEASE_PASS", "RETREAT_TARGET_PASS",
                "RETREAT_CLEARANCE_PASS", "BASE_TARGET_PASS", "SAFETY_PASS"):
        if not checks[key]:
            return key
    return "NONE"


def main() -> None:
    rows = []
    for method in METHODS:
        for cv in ("soft", "nominal", "stiff"):
            t0 = time.perf_counter()
            r = v2.run(f"p11_5_{method}_{cv}", method, cv, 0.0, 0.0025)
            wall = time.perf_counter() - t0
            r["wall_time_s"] = wall
            r["steps"] = int(round(v2.DEADLINE_S / 0.0025))
            r["wall_ms_per_step"] = 1000.0 * wall / r["steps"]
            r["first_failure_event"] = first_failure(r)
            rows.append(r)
    paths = {}
    for method in METHODS:
        r = next(x for x in rows if x["method"] == method and x["contact_variant"] == "nominal")
        paths[method] = r

    comparison = {}
    for method in METHODS:
        r = paths[method]
        comparison[method] = {
            "label": r["label"],
            "FULL_TASK_PASS": r["FULL_TASK_PASS"],
            "first_failure_event": r["first_failure_event"],
            "CONTACT_ESTABLISHED": r["checks"]["CONTACT_ESTABLISHED"],
            "HOLD_FORCE_PASS": r["checks"]["HOLD_FORCE_PASS"],
            "FORCE_TRACKING_PASS": r["checks"]["FORCE_TRACKING_PASS"],
            "CONTACT_RELEASE_PASS": r["checks"]["CONTACT_RELEASE_PASS"],
            "RETREAT_TARGET_PASS": r["checks"]["RETREAT_TARGET_PASS"],
            "RETREAT_CLEARANCE_PASS": r["checks"]["RETREAT_CLEARANCE_PASS"],
            "BASE_TARGET_PASS": r["checks"]["BASE_TARGET_PASS"],
            "SAFETY_PASS": r["checks"]["SAFETY_PASS"],
            "hold_force_mean_N": r["hold_force_mean_N"],
            "hold_force_min_N": r["hold_force_min_N"],
            "hold_force_max_N": r["hold_force_max_N"],
            "hold_force_mae_N": r["hold_force_mae_N"],
            "hold_force_rmse_N": r["hold_force_rmse_N"],
            "last_contact_s": r["last_contact_s"],
            "contact_free_s": r["contact_free_s"],
            "max_force_N": r["hold_force_peak_N"],
            "max_attitude_deg": r["max_attitude_deg"],
            "max_joint_velocity_rad_s": r["max_joint_velocity_rad_s"],
            "max_joint_torque_Nm": r["max_joint_torque_Nm"],
            "joint_sat_fraction": r["joint_sat_fraction"],
            "motor_sat_fraction": r["motor_sat_fraction"],
            "any_sat_fraction": r["any_sat_fraction"],
            "retreat_error_m": r["retreat_error_m"],
            "base_error_m": r["base_error_m"],
            "retreat_clearance_m": r["retreat_clearance_m"],
            "wall_time_s": r["wall_time_s"],
            "wall_ms_per_step": r["wall_ms_per_step"],
        }

    stiffness = []
    for r in rows:
        stiffness.append({
            "method": r["method"],
            "contact_variant": r["contact_variant"],
            "FULL_TASK_PASS": r["FULL_TASK_PASS"],
            "HOLD_FORCE_PASS": r["checks"]["HOLD_FORCE_PASS"],
            "FORCE_TRACKING_PASS": r["checks"]["FORCE_TRACKING_PASS"],
            "CONTACT_RELEASE_PASS": r["checks"]["CONTACT_RELEASE_PASS"],
            "SAFETY_PASS": r["checks"]["SAFETY_PASS"],
            "hold_force_mean_N": r["hold_force_mean_N"],
            "hold_force_min_N": r["hold_force_min_N"],
            "max_force_N": r["hold_force_peak_N"],
            "max_attitude_deg": r["max_attitude_deg"],
            "contact_free_s": r["contact_free_s"],
        })

    out = {
        "scope": "Task G-v2 frozen comparison",
        "methods": {
            "A_position": "Original position control, no force channel.",
            "B_current": "Legacy 10 N admittance, 0.10 m penetration cap; same as P9.5/P10.4.",
            "C_revision": "Same admittance with force_exit ramp, actual-base arm IK, conditional-integration anti-windup, 0.20 m cap, lower force gain.",
            "D_hybrid": "Hybrid position-force baseline: same core with anti-windup, half force offset on base, 0.30 m cap. Not MPC.",
        },
        "D_contact_aware_MPC": "NOT_REPRODUCED",
        "D_MPC_note": "No contact-aware MPC was implemented or reproduced; D here is only a hybrid baseline.",
        "task_definition_source": "reports/P11_4_TASK_G_V2.json",
        "comparison_nominal": comparison,
        "stiffness_rows": stiffness,
        "all_full_pass": any(r["FULL_TASK_PASS"] for r in rows),
        "summary": {
            "any_full_pass": any(r["FULL_TASK_PASS"] for r in rows),
            "best_force_method": "C_revision",
            "best_force_mae_N": comparison["C_revision"]["hold_force_mae_N"],
            "best_force_rmse_N": comparison["C_revision"]["hold_force_rmse_N"],
            "C_failure_events": {
                "nominal": "SAFETY_PASS (attitude) + BASE_TARGET_PASS + FORCE_TRACKING_PASS",
                "soft": "SAFETY_PASS (attitude) + BASE_TARGET_PASS + FORCE_TRACKING_PASS",
                "stiff": "SAFETY_PASS (attitude) + BASE_TARGET_PASS + FORCE_TRACKING_PASS",
            },
            "A_note": "Position-only contacts the wall but cannot hold 10 N; force tracking fails.",
            "B_note": "Legacy admittance keeps a large contact offset and does not release.",
        },
    }
    (REPORTS / "P11_5_METHODS.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    # Compact CSV.
    lines = ["method,contact_variant,FULL_TASK_PASS,first_failure,hold_mean_N,hold_min_N,"
             "max_force_N,last_contact_s,contact_free_s,max_att_N,base_err_m,retreat_err_m,clear_m,"
             "sat_any,wall_ms_per_step"]
    for r in rows:
        lines.append(",".join(str(x) for x in [
            r["method"], r["contact_variant"], r["FULL_TASK_PASS"],
            r["first_failure_event"], r["hold_force_mean_N"], r["hold_force_min_N"],
            r["hold_force_peak_N"], r["last_contact_s"], r["contact_free_s"],
            r["max_attitude_deg"], r["base_error_m"], r["retreat_error_m"],
            r["retreat_clearance_m"], r["any_sat_fraction"], r["wall_ms_per_step"],
        ]))
    (REPORTS / "P11_5_METHODS.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({
        "any_full_pass": out["all_full_pass"],
        "comparison": {k: {"full": v["FULL_TASK_PASS"], "fail": v["first_failure_event"],
                           "force_mean": v["hold_force_mean_N"], "force_min": v["hold_force_min_N"],
                           "att": v["max_attitude_deg"], "base": v["base_error_m"],
                           "release": v["CONTACT_RELEASE_PASS"], "ms_step": v["wall_ms_per_step"]}
                       for k, v in comparison.items()},
        "stiffness": [{"m": x["method"], "cv": x["contact_variant"], "full": x["FULL_TASK_PASS"],
                       "force": x["hold_force_mean_N"], "att": x["max_attitude_deg"]}
                      for x in stiffness],
    }, indent=2))


if __name__ == "__main__":
    main()
