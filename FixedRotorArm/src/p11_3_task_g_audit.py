"""P11.3: Task G exit audit and versioned BASELINE_REVISION.

The original Task G is not modified.  Two runs are compared:

B_current  : the P9.5/P10 admittance baseline (force offset frozen at retreat,
             arm IK driven from the commanded base target).
C_revision : BASELINE_REVISION only: mode switch at retreat, force offset ramped
             to zero, arm IK driven from the measured base pose, lower force-loop
             gains.  No new controller and no threshold relaxation.

The original Task G success text is kept exactly as implemented in p7_core:
final end-effector error <= 0.02 m and at least one contact.  P10 additionally
tested contact release; that is reported separately because it is not in the
original text.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import numpy as np

import p7_core as p7
import p11_core as p11

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"
FMIN, FMAX, TWIN = 5.0, 30.0, 0.20
CONTACT_TARGET = np.array([0.0, 0.4255, 1.52])
BASE_TARGET = np.array([0.0, 0.0055, 1.60])


def best_hold(log: list[dict], start: float, end: float) -> dict:
    best = cur = 0
    best_start = best_end = None
    cur_start = None
    vals = []
    cur_vals = []
    for row in log:
        if not (start <= row["t"] <= end):
            cur = 0
            cur_vals = []
            continue
        ok = (FMIN <= row["sum_normal_force_N"] <= FMAX
              and row["l2_contact"] and not row["l1_contact"]
              and not row["base_contact"])
        if ok:
            if cur == 0:
                cur_start = row["t"]
                cur_vals = []
            cur += 1
            cur_vals.append(float(row["sum_normal_force_N"]))
            if cur > best:
                best = cur
                best_start, best_end = cur_start, row["t"]
                vals = list(cur_vals)
        else:
            cur = 0
            cur_vals = []
    return {
        "samples": int(best),
        "duration_s": float(best * 0.0025),
        "start_s": best_start,
        "end_s": best_end,
        "min_force_N": float(min(vals)) if vals else None,
        "max_force_N": float(max(vals)) if vals else None,
        "pass_0_20_s": bool(best * 0.0025 >= TWIN - 1e-12),
    }


def force_tracking(log: list[dict], start: float, end: float) -> dict:
    vals = [float(r["sum_normal_force_N"]) for r in log
            if start <= r["t"] <= end and r["l2_contact"]]
    if not vals:
        return {"n": 0, "mean_N": None, "mae_N": None, "rmse_N": None}
    err = np.asarray(vals) - 10.0
    return {
        "n": len(vals),
        "mean_N": float(np.mean(vals)),
        "mean_error_N": float(np.mean(err)),
        "mae_N": float(np.mean(np.abs(err))),
        "rmse_N": float(np.sqrt(np.mean(err ** 2))),
    }


def summary(log: list[dict]) -> dict:
    rows = [r for r in log if r["l2_contact"]]
    first_contact = rows[0]["t"] if rows else None
    last_contact = rows[-1]["t"] if rows else None
    final = log[-1]
    return {
        "n_control_samples": len(log),
        "first_l2_contact_s": first_contact,
        "last_l2_contact_s": last_contact,
        "contact_free_duration_after_last_s": (
            float(4.2 - last_contact) if last_contact is not None else 4.2),
        "final_time_s": float(final["t"]),
        "final_force_N": float(final["sum_normal_force_N"]),
        "final_l2_contact": bool(final["l2_contact"]),
        "final_l1_contact": bool(final["l1_contact"]),
        "final_base_contact": bool(final["base_contact"]),
        "final_ee": np.asarray(final["ee"], float).tolist(),
        "final_ee_error_contact_target_m": float(np.linalg.norm(
            np.asarray(final["ee"], float) - CONTACT_TARGET)),
        "final_base": np.asarray(final["base_p"], float).tolist(),
        "final_base_error_m": float(np.linalg.norm(
            np.asarray(final["base_p"], float) - BASE_TARGET)),
        "max_force_N": float(max(r["sum_normal_force_N"] for r in log)),
        "max_attitude_deg": float(max(r["base_att_deg"] for r in log)),
        "max_joint_velocity_rad_s": float(max(
            np.max(np.abs(np.asarray(r["qd"], float))) for r in log)),
        "max_joint_torque_Nm": float(max(
            np.max(np.abs(np.asarray(r["tau_applied"], float))) for r in log)),
        "final_force_target_active": final["force_control_active"],
        "final_force_penetration_m": final["force_penetration_m"],
        "final_force_effective_m": final["force_effective_m"],
        "final_retreat_m": final["retreat_m"],
        "final_target_y_m": final["target_y_m"],
        "final_base_target_y_m": final["base_target_y_m"],
    }


def trace(log: list[dict]) -> list[dict]:
    keys = ("t", "phase", "force_control_active", "force_penetration_m",
            "force_effective_m", "retreat_m", "target_y_m", "base_target_y_m",
            "sum_normal_force_N", "max_penetration_m", "l2_contact",
            "l1_contact", "base_contact", "base_att_deg", "base_pos_err_m",
            "force_meas_prev_N", "force_des_N", "ee", "ee_vel", "base_p", "base_v",
            "q", "qd", "tau_cmd", "tau_applied", "thrust_cmd", "thrust_actual",
            "tau_sat", "motor_sat", "qvel_excess")
    out = []
    for r in log:
        if 3.70 <= r["t"] <= 4.2001:
            row = {k: r[k] for k in keys}
            row.update({
                "ee_y_m": float(r["ee"][1]),
                "ee_vy_m_s": float(r["ee_vel"][1]),
                "base_y_m": float(r["base_p"][1]),
                "base_vy_m_s": float(r["base_v"][1]),
                "qvel_max_rad_s": float(np.max(np.abs(np.asarray(r["qd"], float)))),
                "tau_cmd_max_Nm": float(np.max(np.abs(np.asarray(r["tau_cmd"], float)))),
                "tau_applied_max_Nm": float(np.max(np.abs(np.asarray(r["tau_applied"], float)))),
                "thrust_sum_N": float(np.sum(np.asarray(r["thrust_actual"], float))),
            })
            out.append(row)
    return out


def task_verdict(run: dict, *, contact_release_required: bool) -> dict:
    s = run["summary"]
    hold = run["hold"]
    att = s["max_attitude_deg"]
    base_y = max(abs(float(r["base_p"][1])) for r in run["_log"])
    checks = {
        "contact_established": bool(s["first_l2_contact_s"] is not None),
        "hold_5_30_l2_0_20s": bool(hold["pass_0_20_s"]),
        "final_ee_tol_0_02": bool(s["final_ee_error_contact_target_m"] <= 0.02),
        "no_l1_or_base_contact": bool(not s["final_l1_contact"] and
                                      not s["final_base_contact"]),
        "max_force_le_30": bool(s["max_force_N"] <= 30.0),
        "max_attitude_le_15": bool(att <= 15.0),
        "max_joint_velocity_le_8": bool(s["max_joint_velocity_rad_s"] <= 8.0),
        "max_joint_torque_le_5": bool(s["max_joint_torque_Nm"] <= 5.0),
        "base_y_le_0_30": bool(base_y <= 0.30),
    }
    if contact_release_required:
        checks["contact_released_at_final"] = bool(not s["final_l2_contact"])
    full = all(checks.values())
    return {
        "checks": checks,
        "full_task_g_pass": bool(full),
        "explicit_original_task_g_task_success": bool(
            s["final_ee_error_contact_target_m"] <= 0.02 and
            s["max_force_N"] > 0.0),
        "note": "Original Task G does not define a retreat target, a no-contact hold, or a base tolerance.",
    }


def run(mode: str, label: str, *, current: bool) -> dict:
    kwargs = dict(duration=4.2, approach_speed=0.052, contact_variant="nominal",
                  force_des_N=10.0, force_penetration_max_m=0.10,
                  retreat_start_s=3.80, retreat_distance_m=0.02,
                  retreat_ramp_s=0.4, collect_log=True)
    if current:
        kwargs.update(force_kp_m_per_N=5e-4, force_ki_m_per_N_s=2e-4,
                      retreat_mode="legacy", arm_base_mode="command")
    else:
        kwargs.update(force_kp_m_per_N=2e-4, force_ki_m_per_N_s=5e-5,
                      force_anti_windup=True,
                      retreat_mode="force_exit", force_exit_ramp_s=0.20,
                      arm_base_mode="actual")
    s = p11.simulate(mode, "contact_safe", **kwargs)
    log = s["_log"]
    hold = best_hold(log, 3.05, 3.80)
    tr = trace(log)
    # First exit event: target / force offset / contact at the retreat boundary.
    first_exit = next((r for r in log if r["t"] >= 3.80), None)
    last_pre_exit = next((r for r in reversed(log) if r["t"] < 3.80), None)
    return {
        "label": label,
        "config": kwargs,
        "summary": summary(log),
        "hold": hold,
        "force_tracking_hold": force_tracking(log, 3.20, 3.80),
        "exit_trace": tr,
        "exit_first": first_exit,
        "last_pre_exit": last_pre_exit,
        "task_verdict": task_verdict({"summary": summary(log), "hold": hold,
                                      "_log": log}, contact_release_required=True),
        "_log": log,
    }


def main() -> None:
    b = run("A", "B_current_admittance", current=True)
    c = run("A", "C_revision_force_exit", current=False)
    # Record the exact match between p7_core and p11_core legacy path.
    p7_b = p7.simulate("A", "contact_safe", duration=4.2, approach_speed=0.052,
                       force_des_N=10.0, force_penetration_max_m=0.10,
                       retreat_start_s=3.80, retreat_distance_m=0.02,
                       retreat_ramp_s=0.4, collect_log=True,
                       force_kp_m_per_N=5e-4, force_ki_m_per_N_s=2e-4)
    parity = {
        "final_pos_abs": abs(float(p7_b["pos_error_final_m"]) -
                             b["summary"]["final_ee_error_contact_target_m"]),
        "p7_final_force": float(p7_b["_log"][-1]["sum_normal_force_N"]),
        "p11_final_force": b["summary"]["final_force_N"],
        "p7_last_contact": max(float(r["t"]) for r in p7_b["_log"] if r["l2_contact"]),
        "p11_last_contact": b["summary"]["last_l2_contact_s"],
        "p7_task_success": bool(p7_b["task_success"]),
    }
    payload = {
        "stage": "P11.3",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "task": "Task G unchanged: 4.2 s, approach-establish-hold-retreat, contact force 5-30 N, continuous >=0.20 s, final EE <=0.02 m",
        "phase_definition_s": {"approach": [0.0, 2.95], "establish": [2.95, 3.05],
                               "hold": [3.05, 3.80], "retreat": [3.80, 4.20]},
        "baseline_revision": {
            "label": "BASELINE_REVISION",
            "changes": [
                "retreat mode switch disables the force channel at t=3.80 s",
                "stored admittance penetration offset is ramped to zero over 0.20 s instead of frozen",
                "arm inverse kinematics uses the measured base pose, not the commanded base target",
                "force-loop gains lowered from kp=5e-4, ki=2e-4 to kp=2e-4, ki=5e-5",
                "conditional-integration anti-windup enabled at the penetration bounds",
            ],
            "not_claimed_as_novel": True,
        },
        "parity_p7_vs_p11_legacy": parity,
        "exit_trace": {
            "sample_period_s": 0.0025,
            "window_s": [3.70, 4.20],
            "B_current_last_control_step_s": max(r["t"] for r in b["_log"]),
            "C_revision_last_control_step_s": max(r["t"] for r in c["_log"]),
        },
        "B_current": {k: v for k, v in b.items() if k != "_log"},
        "C_revision": {k: v for k, v in c.items() if k != "_log"},
        "root_cause": {
            "force_setpoint_10N": "10 N was active during hold, but measured hold force was about 5.1 N; the admittance integrator drove the internal penetration offset to its 0.10 m cap.",
            "exit_target": "At t=3.80 s the B_current target remained y=0.5255 m (contact target 0.4255 + 0.10 m offset); at 4.20 s it was 0.5055 m. The base target remained forward and the arm was still in contact.",
            "ik_base_mismatch": "B_current computes arm IK from the commanded base target, not the measured base pose. The base lag therefore appears as end-effector error and prevents the retreat from clearing the wall within 0.02 m retreat.",
            "first_failure_event": "At the first retreat sample t=3.80 s, the force channel is disabled but the 0.10 m penetration offset is frozen; target y remains 0.5255 m and l2 contact is still true.",
            "last_effective_control_step": "The last pre-retreat control row is t=3.7975 s; after that the force channel is not effective and the exit is purely a position target change.",
        },
        "conclusion": {
            "B_current_full_task_g": bool(b["task_verdict"]["full_task_g_pass"]),
            "C_revision_full_task_g": bool(c["task_verdict"]["full_task_g_pass"]),
            "C_revision_releases_contact": bool(not c["summary"]["final_l2_contact"]),
            "C_revision_final_ee_error_m": c["summary"]["final_ee_error_contact_target_m"],
            "C_revision_contact_free_s": c["summary"]["contact_free_duration_after_last_s"],
            "original_task_g_underspecified": [
                "no retreat target",
                "no required no-contact hold",
                "no base position tolerance",
                "10 N setpoint tolerance unspecified; original Task G only says 5-30 N",
            ],
        },
        "interpretation": (
            "The exit failure is an implementation/definition problem, not evidence for a new algorithm. "
            "The force loop is wound to its 0.10 m cap; at retreat it is frozen, while only 0.02 m is removed. "
            "A mode-switched, anti-windup exit with measured-base IK releases contact, but the original "
            "contact target and retreat target are the same point, so a meaningful positive clearance and "
            "the 0.02 m final tolerance cannot both be met. This is the basis for Task G-v2."
        ),
    }
    (OUT / "P11_3_TASK_G_AUDIT.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    with (OUT / "P11_3_EXIT_TRACE.csv").open("w", newline="", encoding="utf-8") as f:
        fields = ["run", "t", "phase", "force_control_active", "force_penetration_m",
                  "force_effective_m", "retreat_m", "target_y_m", "base_target_y_m",
                  "sum_normal_force_N", "max_penetration_m", "l2_contact",
                  "l1_contact", "base_contact", "base_att_deg", "base_pos_err_m",
                  "force_meas_prev_N", "force_des_N", "ee_y_m", "ee_vy_m_s",
                  "base_y_m", "base_vy_m_s", "qvel_max_rad_s", "tau_cmd_max_Nm",
                  "tau_applied_max_Nm", "thrust_sum_N", "tau_sat", "motor_sat",
                  "qvel_excess"]
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        for name, rows in (("B_current", b["exit_trace"]), ("C_revision", c["exit_trace"])):
            for row in rows:
                w.writerow({"run": name, **row})
    print(json.dumps({
        "parity": parity,
        "B": {"full": b["task_verdict"]["full_task_g_pass"],
              "final_ee": b["summary"]["final_ee_error_contact_target_m"],
              "final_contact": b["summary"]["final_l2_contact"],
              "last_contact": b["summary"]["last_l2_contact_s"],
              "hold_s": b["hold"]["duration_s"], "hold_min": b["hold"]["min_force_N"],
              "hold_max": b["hold"]["max_force_N"], "att": b["summary"]["max_attitude_deg"]},
        "C": {"full": c["task_verdict"]["full_task_g_pass"],
              "final_ee": c["summary"]["final_ee_error_contact_target_m"],
              "final_contact": c["summary"]["final_l2_contact"],
              "last_contact": c["summary"]["last_l2_contact_s"],
              "hold_s": c["hold"]["duration_s"], "hold_min": c["hold"]["min_force_N"],
              "hold_max": c["hold"]["max_force_N"], "att": c["summary"]["max_attitude_deg"]},
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
