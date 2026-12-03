"""P11.4 / P11.5: frozen Task G-v2 and mature-method comparison.

Task G-v2 is created only because P11.3 shows that the original Task G has a
retreat-clearance conflict: the same 4.2 s task cannot simultaneously keep the
final EE within 0.02 m of the contact target and maintain positive normal
clearance with a sustained no-contact interval.  The v2 definition below is
frozen before the method comparison and is never used to retroactively pass
the original Task G.

This script does not claim a new controller.  A/B/C/D are position control,
the legacy admittance loop, a baseline-repaired admittance loop, and a hybrid
force-distribution variant of the same baseline.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np

import p11_core as new
import p7_core as p7

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"

FORCE_TARGET_N = 10.0
FORCE_TOL_N = 2.0
HOLD_WINDOW = (3.20, 3.60)
DWELL_WINDOW = (3.05, 3.60)
RETREAT_START_S = 3.60
RETREAT_RAMP_S = 0.50
RETREAT_DISTANCE_M = 0.03
CONTACT_TARGET = np.array([0.0, 0.4255, 1.52])
RETREAT_TARGET = np.array([0.0, 0.3955, 1.52])
BASE_TARGET = np.array([0.0, 0.0055, 1.60])
RETREAT_TOL_M = 0.02
BASE_TOL_M = 0.05
CLEARANCE_TOL_M = 0.02
NO_CONTACT_HOLD_S = 0.20
ATT_TOL_DEG = 15.0
MAX_FORCE_SAFE_N = 30.0
MAX_QVEL = 8.0
MAX_TAU = 5.0
DEADLINE_S = 4.2


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run(label: str, method: str, contact_variant: str = "nominal",
        base_offset: float = 0.0, dt: float = 0.0025) -> dict[str, Any]:
    common = dict(
        duration=DEADLINE_S, approach_speed=0.052, contact_variant=contact_variant,
        initial_base_offset=np.array([0.0, base_offset, 0.0]) if base_offset else None,
        dt_phys=dt, collect_log=True,
        retreat_start_s=RETREAT_START_S, retreat_distance_m=RETREAT_DISTANCE_M,
        retreat_ramp_s=RETREAT_RAMP_S, base_retreat_distance_m=0.0,
    )
    if method == "A_position":
        s = new.simulate(
            "A", "contact_safe", force_des_N=None, retreat_mode="legacy",
            arm_base_mode="command", **common)
    elif method == "B_current":
        s = new.simulate(
            "A", "contact_safe", force_des_N=FORCE_TARGET_N,
            force_penetration_max_m=0.10, force_kp_m_per_N=5e-4,
            force_ki_m_per_N_s=2e-4, retreat_mode="legacy",
            arm_base_mode="command", **common)
    elif method == "C_revision":
        s = new.simulate(
            "A", "contact_safe", force_des_N=FORCE_TARGET_N,
            force_penetration_max_m=0.20, force_kp_m_per_N=2e-4,
            force_ki_m_per_N_s=5e-5, force_anti_windup=True,
            retreat_mode="force_exit",
            force_exit_ramp_s=0.20, arm_base_mode="actual", **common)
    elif method == "D_hybrid":
        s = new.simulate(
            "A", "contact_safe", force_des_N=FORCE_TARGET_N,
            force_penetration_max_m=0.30, force_kp_m_per_N=2e-4,
            force_ki_m_per_N_s=5e-5, force_anti_windup=True,
            retreat_mode="force_exit",
            force_exit_ramp_s=0.20, arm_base_mode="actual",
            force_base_gain=0.5, **common)
    else:
        raise ValueError(method)

    log = s["_log"]
    final = log[-1]
    times = np.array([r["t"] for r in log])
    l2 = np.array([r["l2_contact"] for r in log], dtype=bool)
    force = np.array([r["sum_normal_force_N"] for r in log])
    ee = np.array([r["ee"] for r in log])
    base = np.array([r["base_p"] for r in log])
    att = np.array([r["base_att_deg"] for r in log])

    contact_times = times[l2]
    first_contact = float(contact_times[0]) if len(contact_times) else None
    last_contact = float(contact_times[-1]) if len(contact_times) else None
    contact_free = DEADLINE_S - last_contact if last_contact is not None else 0.0

    hold_mask = (times >= HOLD_WINDOW[0]) & (times <= HOLD_WINDOW[1])
    dwell_mask = (times >= DWELL_WINDOW[0]) & (times <= DWELL_WINDOW[1])
    hold_force = force[hold_mask]
    dwell_force = force[dwell_mask]
    dwell_l2 = l2[dwell_mask]
    hold_l2 = l2[hold_mask]

    def longest_run(mask: np.ndarray) -> float:
        best = cur = 0
        for flag in mask:
            cur = cur + 1 if bool(flag) else 0
            best = max(best, cur)
        return float(best * dt)

    hold_force_pass = (
        first_contact is not None
        and bool(np.any(hold_l2))
        and float(np.nanmin(hold_force)) >= 5.0
        and float(np.nanmax(hold_force)) <= 30.0
        and longest_run(dwell_l2) >= NO_CONTACT_HOLD_S
    )
    force_tracking_pass = bool(
        hold_mask.sum() > 0
        and np.all(np.abs(hold_force - FORCE_TARGET_N) <= FORCE_TOL_N)
        and np.all(hold_l2)
    )
    contact_target_error_hold = float(np.nanmax(
        np.linalg.norm(ee[hold_mask] - CONTACT_TARGET, axis=1))) if hold_mask.sum() else float("inf")
    retreat_error = float(np.linalg.norm(final["ee"] - RETREAT_TARGET))
    base_error = float(np.linalg.norm(final["base_p"] - BASE_TARGET))
    clearance = float(final["min_wall_clearance_m"])
    contact_release = (
        last_contact is not None
        and contact_free >= NO_CONTACT_HOLD_S
        and not bool(final["l2_contact"])
        and not bool(final["l1_contact"])
    )
    max_tau = float(max(np.max(np.abs(np.asarray(r["tau_cmd"], float))) for r in log))
    joint_sat_fraction = float(np.mean([bool(r["tau_sat"]) for r in log]))
    motor_sat_fraction = float(np.mean([bool(r["motor_sat"]) for r in log]))
    any_sat_fraction = float(np.mean([bool(r["tau_sat"]) or bool(r["motor_sat"]) for r in log]))
    safety = (
        s["max_contact_force_N"] <= MAX_FORCE_SAFE_N
        and s["max_base_attitude_deg"] <= ATT_TOL_DEG
        and s["max_joint_velocity_rad_s"] <= MAX_QVEL
        and max_tau <= MAX_TAU
    )
    checks = {
        "CONTACT_TARGET_PASS": contact_target_error_hold <= RETREAT_TOL_M,
        "CONTACT_ESTABLISHED": first_contact is not None,
        "HOLD_FORCE_PASS": hold_force_pass,
        "FORCE_TRACKING_PASS": force_tracking_pass,
        "CONTACT_RELEASE_PASS": bool(contact_release),
        "RETREAT_TARGET_PASS": retreat_error <= RETREAT_TOL_M,
        "RETREAT_CLEARANCE_PASS": clearance >= CLEARANCE_TOL_M,
        "BASE_TARGET_PASS": base_error <= BASE_TOL_M,
        "SAFETY_PASS": bool(safety),
    }
    full = all(checks.values())
    return {
        "label": label,
        "method": method,
        "contact_variant": contact_variant,
        "base_offset": base_offset,
        "dt": dt,
        "checks": checks,
        "FULL_TASK_PASS": full,
        "contact_target_error_hold_m": contact_target_error_hold,
        "retreat_error_m": retreat_error,
        "retreat_clearance_m": clearance,
        "base_error_m": base_error,
        "first_contact_s": first_contact,
        "last_contact_s": last_contact,
        "contact_free_s": contact_free,
        "hold_force_mean_N": float(np.nanmean(hold_force)) if len(hold_force) else float("nan"),
        "hold_force_min_N": float(np.nanmin(hold_force)) if len(hold_force) else float("nan"),
        "hold_force_max_N": float(np.nanmax(hold_force)) if len(hold_force) else float("nan"),
        "hold_force_mae_N": float(np.nanmean(np.abs(hold_force - FORCE_TARGET_N))) if len(hold_force) else float("nan"),
        "hold_force_rmse_N": float(np.sqrt(np.nanmean((hold_force - FORCE_TARGET_N) ** 2))) if len(hold_force) else float("nan"),
        "hold_force_peak_N": float(s["max_contact_force_N"]),
        "max_attitude_deg": float(s["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
        "max_joint_torque_Nm": max_tau,
        "joint_sat_fraction": joint_sat_fraction,
        "motor_sat_fraction": motor_sat_fraction,
        "any_sat_fraction": any_sat_fraction,
        "max_thrust_cmd_N": float(max(np.max(np.asarray(r["thrust_cmd"], float)) for r in log)),
        "final_time_s": float(final["t"]),
        "final_ee": [float(x) for x in final["ee"]],
        "final_base": [float(x) for x in final["base_p"]],
        "final_force_N": float(final["sum_normal_force_N"]),
        "final_l2_contact": bool(final["l2_contact"]),
        "final_l1_contact": bool(final["l1_contact"]),
        "final_base_contact": bool(final["base_contact"]),
    }


def main() -> None:
    REPORTS.mkdir(parents=True, exist_ok=True)
    model_sha = sha256(MODEL)
    task = {
        "name": "Task G-v2",
        "status": "FROZEN_BEFORE_METHOD_COMPARISON",
        "why_new_task": (
            "Original Task G uses the contact target as the only terminal target and does "
            "not define a positive-clearance retreat target, a no-contact hold, or a base "
            "tolerance. P11.3 shows the same terminal point cannot satisfy both the 0.02 m "
            "contact-target bound and a sustained positive-clearance release."
        ),
        "contact_target_m": CONTACT_TARGET.tolist(),
        "contact_target_tol_m": RETREAT_TOL_M,
        "force_target_N": FORCE_TARGET_N,
        "force_tol_N": FORCE_TOL_N,
        "hold_window_s": list(HOLD_WINDOW),
        "contact_dwell_window_s": list(DWELL_WINDOW),
        "min_hold_dwell_s": NO_CONTACT_HOLD_S,
        "retreat_target_m": RETREAT_TARGET.tolist(),
        "retreat_target_tol_m": RETREAT_TOL_M,
        "retreat_normal_clearance_min_m": CLEARANCE_TOL_M,
        "no_contact_hold_s": NO_CONTACT_HOLD_S,
        "base_target_m": BASE_TARGET.tolist(),
        "base_position_tol_m": BASE_TOL_M,
        "base_attitude_tol_deg": ATT_TOL_DEG,
        "deadline_s": DEADLINE_S,
        "retreat_start_s": RETREAT_START_S,
        "retreat_ramp_s": RETREAT_RAMP_S,
        "safety": {
            "max_contact_force_N": MAX_FORCE_SAFE_N,
            "max_attitude_deg": ATT_TOL_DEG,
            "max_joint_velocity_rad_s": MAX_QVEL,
            "max_joint_torque_Nm": MAX_TAU,
            "forbid_l1_and_base_contact": True,
        },
        "model_sha256": model_sha,
        "note": (
            "10 N is retained as the target because P9.5/P10.4 used a 10 N admittance "
            "setpoint. The 5-30 N range in the original Task G remains a separate hold "
            "acceptance criterion; it is not used as the v2 force-tracking target."
        ),
    }

    methods = {}
    for method in ("A_position", "B_current", "C_revision", "D_hybrid"):
        methods[method] = run(f"v2_{method}_nominal", method)

    variants = []
    for cv in ("soft", "nominal", "stiff"):
        for off in (0.0, -0.002, 0.002):
            variants.append(run(f"v2_C_{cv}_off{off:+.3f}", "C_revision", cv, off))
    dt_variants = []
    for dt in (0.0025, 0.00125, 0.000625, 0.0005):
        dt_variants.append(run(f"v2_C_dt{dt:.6f}", "C_revision", "nominal", 0.0, dt))

    # Diagnostic lower-band variant, explicitly not the frozen v2 target.
    s5 = new.simulate(
        "A", "contact_safe", duration=DEADLINE_S, approach_speed=0.052,
        retreat_start_s=RETREAT_START_S, retreat_distance_m=RETREAT_DISTANCE_M,
        retreat_ramp_s=RETREAT_RAMP_S, force_des_N=5.0,
        force_penetration_max_m=0.10, force_kp_m_per_N=2e-4,
        force_ki_m_per_N_s=5e-5, retreat_mode="force_exit",
        force_exit_ramp_s=0.2, arm_base_mode="actual",
        base_retreat_distance_m=0.0, collect_log=True)
    log5 = s5["_log"]
    t5 = np.array([r["t"] for r in log5])
    f5 = np.array([r["sum_normal_force_N"] for r in log5])
    h5 = f5[(t5 >= HOLD_WINDOW[0]) & (t5 <= HOLD_WINDOW[1])]
    last5 = max([r["t"] for r in log5 if r["l2_contact"]], default=None)
    lower_band = {
        "label": "v2_C_lower_band_5N_diagnostic",
        "explicitly_not_v2": True,
        "force_target_N": 5.0,
        "hold_force_mean_N": float(np.mean(h5)),
        "hold_force_min_N": float(np.min(h5)),
        "hold_force_max_N": float(np.max(h5)),
        "max_force_N": float(s5["max_contact_force_N"]),
        "max_attitude_deg": float(s5["max_base_attitude_deg"]),
        "last_contact_s": last5,
        "contact_free_s": DEADLINE_S - float(last5) if last5 is not None else 0.0,
        "final_ee": [float(x) for x in log5[-1]["ee"]],
        "retreat_error_m": float(np.linalg.norm(np.array(log5[-1]["ee"]) - RETREAT_TARGET)),
        "final_base": [float(x) for x in log5[-1]["base_p"]],
        "base_error_m": float(np.linalg.norm(np.array(log5[-1]["base_p"]) - BASE_TARGET)),
        "final_clearance_m": float(log5[-1]["min_wall_clearance_m"]),
        "final_l2_contact": bool(log5[-1]["l2_contact"]),
        "note": "Diagnostic only; not a retroactive relaxation of Task G-v2.",
    }

    # Original Task G conflict table at the same controller/geometry.
    conflict = []
    for d in (0.005, 0.008, 0.010, 0.012, 0.015, 0.020):
        s = new.simulate(
            "A", "contact_safe", duration=4.2, approach_speed=0.052,
            retreat_start_s=3.80, retreat_distance_m=d, retreat_ramp_s=0.4,
            force_des_N=10.0, force_penetration_max_m=0.10,
            force_kp_m_per_N=2e-4, force_ki_m_per_N_s=5e-5,
            retreat_mode="force_exit", force_exit_ramp_s=0.2,
            arm_base_mode="actual", collect_log=True)
        log = s["_log"]
        t = np.array([r["t"] for r in log])
        l2 = np.array([r["l2_contact"] for r in log])
        last = float(t[l2][-1]) if np.any(l2) else None
        final = log[-1]
        conflict.append({
            "retreat_distance_m": d,
            "last_contact_s": last,
            "contact_free_s": 4.2 - last if last is not None else 0.0,
            "final_ee_contact_target_error_m": float(np.linalg.norm(
                np.array(final["ee"]) - CONTACT_TARGET)),
            "final_min_wall_clearance_m": float(final["min_wall_clearance_m"]),
            "final_l2_contact": bool(final["l2_contact"]),
        })

    out = {
        "task_definition": task,
        "methods": methods,
        "variant_rows": variants,
        "dt_rows": dt_variants,
        "lower_band_diagnostic": lower_band,
        "original_task_g_conflict_table": conflict,
        "summary": {
            "any_method_full_pass": any(bool(r["FULL_TASK_PASS"]) for r in methods.values()),
            "C_force_tracking_pass": methods["C_revision"]["checks"]["FORCE_TRACKING_PASS"],
            "C_attitude_safety_pass": methods["C_revision"]["checks"]["SAFETY_PASS"],
            "C_selected_failure_event": (
                "FORCE_TRACKING_AND_ATTITUDE" if not methods["C_revision"]["checks"]["FORCE_TRACKING_PASS"]
                else "SAFETY" if not methods["C_revision"]["checks"]["SAFETY_PASS"] else "NONE"
            ),
            "original_task_g_conflict_rows": conflict,
        },
    }
    (REPORTS / "P11_4_TASK_G_V2.json").write_text(
        json.dumps(out, indent=2), encoding="utf-8")
    # CSV of all rows.
    rows = list(methods.values()) + variants + dt_variants
    csv_lines = ["label,method,FULL_TASK_PASS,CONTACT_ESTABLISHED,HOLD_FORCE_PASS,"
                 "FORCE_TRACKING_PASS,CONTACT_RELEASE_PASS,RETREAT_TARGET_PASS,"
                 "BASE_TARGET_PASS,SAFETY_PASS,hold_force_mean_N,hold_force_min_N,"
                 "hold_force_max_N,hold_force_mae_N,max_force_N,max_attitude_deg,"
                 "retreat_error_m,base_error_m,last_contact_s,contact_free_s,"
                 "retreat_clearance_m,final_l2_contact"]
    for r in rows:
        c = r["checks"]
        csv_lines.append(",".join(str(x) for x in [
            r["label"], r["method"], r["FULL_TASK_PASS"],
            c["CONTACT_ESTABLISHED"], c["HOLD_FORCE_PASS"],
            c["FORCE_TRACKING_PASS"], c["CONTACT_RELEASE_PASS"],
            c["RETREAT_TARGET_PASS"], c["BASE_TARGET_PASS"], c["SAFETY_PASS"],
            r["hold_force_mean_N"], r["hold_force_min_N"], r["hold_force_max_N"],
            r["hold_force_mae_N"], r["hold_force_peak_N"], r["max_attitude_deg"],
            r["retreat_error_m"], r["base_error_m"], r["last_contact_s"],
            r["contact_free_s"], r["retreat_clearance_m"], r["final_l2_contact"],
        ]))
    (REPORTS / "P11_4_TASK_G_V2.csv").write_text("\n".join(csv_lines) + "\n", encoding="utf-8")

    print(json.dumps({
        "task_model_sha": model_sha,
        "methods": {k: {"full": v["FULL_TASK_PASS"], "force": v["checks"]["FORCE_TRACKING_PASS"],
                        "safety": v["checks"]["SAFETY_PASS"],
                        "hold_mean": v["hold_force_mean_N"], "att": v["max_attitude_deg"],
                        "last_contact": v["last_contact_s"], "retreat_err": v["retreat_error_m"],
                        "base_err": v["base_error_m"], "clear": v["retreat_clearance_m"]}
                    for k, v in methods.items()},
        "any_full": out["summary"]["any_method_full_pass"],
        "lower_band": lower_band,
    }, indent=2))


if __name__ == "__main__":
    main()
