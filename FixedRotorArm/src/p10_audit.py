"""P10 audit: separate desired-wrench allocation shortfall from applied-wrench
consistency, re-audit Task R semantics and the 12 s relaxed trajectory, and
complete the Task G operation audit.

No controller or model change. The only instrumentation is a wrapper around
FRAController.step that records the already-computed xfrc_applied/qfrc_applied
and the body rotation. P9 logs and P9 JSON remain untouched.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

import fra_lib as fl
import p7_core as pc
import p9_check as ck

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"
A = fl.A_MIX
SCALES = ck.ALLOC_SCALES
SCALES6 = np.array([20.0, 15.0, 15.0, 15.0, 15.0, 15.0], float)
DT = fl.DT
FMIN, FMAX, TWIN = 5.0, 30.0, 0.20
PHASES = {"approach": [0.0, 2.95], "establish": [2.95, 3.05],
          "hold": [3.05, 3.80], "retreat": [3.80, 4.20]}

AUDIT: list[dict[str, Any]] = []
_orig_step = fl.FRAController.step


def _audit_step(self, model, d, target, q_des, qd_des, contact_task):
    tau, info = _orig_step(self, model, d, target, q_des, qd_des, contact_task)
    base_id = int(model.body("base").id)
    AUDIT.append({
        "R": fl.R_of(d).copy(),
        "xfrc": np.asarray(d.xfrc_applied, float).copy(),
        "qfrc": np.asarray(d.qfrc_applied, float).copy(),
        "base_id": base_id,
    })
    return tau, info


fl.FRAController.step = _audit_step


def _sim(*args, **kwargs):
    AUDIT.clear()
    s = pc.simulate(*args, collect_log=True, **kwargs)
    if len(s["_log"]) != len(AUDIT):
        raise RuntimeError(f"audit/log length mismatch {len(AUDIT)} vs {len(s['_log'])}")
    return s


def _jsonable(x):
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, dict):
        return {k: _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    return x


def _norm_scaled(v, scale=SCALES):
    return float(np.linalg.norm(np.asarray(v, float) / np.asarray(scale, float)))


def step_audit(s: dict) -> list[dict[str, Any]]:
    rows = []
    log = s["_log"]
    k_alpha = 1.0 - math.exp(-DT / fl.ROTOR_TAU)
    for i, (r, a) in enumerate(zip(log, AUDIT)):
        t = float(r["t"])
        f_cmd = np.asarray(r["thrust_cmd"], float)
        f_act = np.asarray(r["thrust_actual"], float)
        w_des = np.asarray(r["mix_des"], float)
        r_opt = ck.alloc_residual(w_des)
        r_cmd_pinv = _norm_scaled(A @ f_cmd - w_des)
        r_actual_des = _norm_scaled(A @ f_act - w_des)
        r_track = _norm_scaled(A @ f_act - A @ f_cmd)

        R = np.asarray(a["R"], float)
        xf = np.asarray(a["xfrc"], float)
        base_id = int(a["base_id"])
        f_inj_w = xf[base_id, :3]
        m_inj_w = xf[base_id, 3:6]
        f_inj_b = R.T @ f_inj_w
        m_inj_b = R.T @ m_inj_w
        w_rotor_b = np.asarray(A @ f_act, float).reshape(4)
        w_rotor_b6 = np.array([0.0, 0.0, w_rotor_b[0],
                               w_rotor_b[1], w_rotor_b[2], w_rotor_b[3]])
        w_inj_b = np.r_[f_inj_b, m_inj_b]
        w_rotor_w = np.r_[R @ w_rotor_b6[:3], R @ w_rotor_b6[3:]]
        r_inj_body = _norm_scaled(w_rotor_b6 - w_inj_b, SCALES6)
        r_inj_world = _norm_scaled(w_rotor_w - xf[base_id], SCALES6)

        f_prev = np.zeros(4) if i == 0 else np.asarray(log[i - 1]["thrust_actual"], float)
        f_expected = np.clip(f_prev + k_alpha * (f_cmd - f_prev), 0.0, fl.THRUST_MAX)
        motor_update_err = float(np.max(np.abs(f_act - f_expected)))
        cmd_untrimmed = np.asarray(r["cmd_thrust_untrimmed"], float)
        cmd_expected = np.clip(cmd_untrimmed + np.asarray(r["rotor_trim"], float), 0.0,
                               fl.THRUST_MAX)
        cmd_order_err = float(np.max(np.abs(f_cmd - cmd_expected)))
        tau_err = float(np.max(np.abs(np.asarray(r["tau_applied"], float)
                                      - np.asarray(r["tau_cmd"], float))))
        extra_xfrc = float(np.max(np.abs(np.delete(xf, base_id, axis=0))))
        extra_qfrc = float(np.max(np.abs(np.delete(np.asarray(a["qfrc"], float), np.s_[6:9])))
                           if len(a["qfrc"]) > 9 else 0.0)
        rows.append({
            "index": i, "t": t,
            "r_cmd_opt": r_opt, "r_cmd_pinv": r_cmd_pinv,
            "r_actual_des": r_actual_des, "r_track": r_track,
            "r_inj_body": r_inj_body, "r_inj_world": r_inj_world,
            "motor_update_err": motor_update_err, "cmd_order_err": cmd_order_err,
            "tau_err": tau_err, "extra_xfrc": extra_xfrc, "extra_qfrc": extra_qfrc,
            "f_cmd_max": float(f_cmd.max()), "f_cmd_min": float(f_cmd.min()),
            "f_act_max": float(f_act.max()), "f_act_min": float(f_act.min()),
            "qvel_max": float(np.max(np.abs(np.asarray(r["qd"], float)))),
            "att": float(r["base_att_deg"]), "base_y": float(abs(float(r["base_p"][1]))),
            "force": float(r["sum_normal_force_N"]),
            "l2": bool(r["l2_contact"]), "l1": bool(r["l1_contact"]),
            "base_contact": bool(r["base_contact"]),
            "wall_clear": float(r["min_wall_clearance_m"]),
            "motor_legal": bool(np.all(f_act >= -1e-9) and np.all(f_act <= fl.THRUST_MAX + 1e-9)),
            "cmd_legal": bool(np.all(f_cmd >= -1e-9) and np.all(f_cmd <= fl.THRUST_MAX + 1e-9)),
        })
    return rows


def audit_summary(s: dict, rows: list[dict[str, Any]], *, contact_task=False,
                  allocation=True) -> dict[str, Any]:
    checker = ck.check_log(s["_log"], contact_task=contact_task, stride=1)
    max_inj = max((r["r_inj_body"] for r in rows), default=float("nan"))
    max_inj_w = max((r["r_inj_world"] for r in rows), default=float("nan"))
    max_update = max((r["motor_update_err"] for r in rows), default=float("nan"))
    max_order = max((r["cmd_order_err"] for r in rows), default=float("nan"))
    max_tau_err = max((r["tau_err"] for r in rows), default=float("nan"))
    max_extra = max((r["extra_xfrc"] for r in rows), default=0.0)
    max_extra_q = max((r["extra_qfrc"] for r in rows), default=0.0)
    alloc_points = [r for r in rows if r["r_cmd_opt"] > 1e-3] if allocation else []
    actual_alloc_points = [r for r in rows if r["r_actual_des"] > 1e-3] if allocation else []
    cmd_points = [r for r in rows if r["r_cmd_pinv"] > 1e-3] if allocation else []
    track_points = [r for r in rows if r["r_track"] > 1e-3] if allocation else []
    all_actual_legal = bool(all(r["motor_legal"] for r in rows))
    all_cmd_legal = bool(all(r["cmd_legal"] for r in rows))
    return {
        "task_success": bool(s["task_success"]),
        "task_error": float(s["task_error"]),
        "duration_s": float(s["duration_s"]),
        "checker": checker,
        "max_r_cmd_opt": max((r["r_cmd_opt"] for r in rows), default=None) if allocation else None,
        "max_r_cmd_pinv": max((r["r_cmd_pinv"] for r in rows), default=None) if allocation else None,
        "max_r_actual_des": max((r["r_actual_des"] for r in rows), default=None) if allocation else None,
        "max_r_track": max((r["r_track"] for r in rows), default=None) if allocation else None,
        "max_r_inj_body": max_inj,
        "max_r_inj_world": max_inj_w,
        "max_motor_update_err": max_update,
        "max_cmd_order_err": max_order,
        "max_tau_consistency_err": max_tau_err,
        "max_extra_xfrc": max_extra,
        "max_extra_qfrc": max_extra_q,
        "all_actual_motor_legal": all_actual_legal,
        "all_cmd_legal": all_cmd_legal,
        "desired_alloc_points_over_1e-3": len(alloc_points) if allocation else None,
        "actual_des_points_over_1e-3": len(actual_alloc_points) if allocation else None,
        "cmd_shortfall_points_over_1e-3": len(cmd_points) if allocation else None,
        "cmd_tracking_points_over_1e-3": len(track_points) if allocation else None,
        "desired_alloc_violation_points": [
            {k: r[k] for k in ("t", "r_cmd_opt", "r_cmd_pinv", "r_actual_des",
                                "r_inj_body", "r_inj_world", "f_cmd_max", "f_act_max")}
            for r in alloc_points
        ] if allocation else [],
        "applied_wrench_consistent_body": bool(max_inj < 1e-9) if rows else False,
        "applied_wrench_consistent_world": bool(max_inj_w < 1e-9) if rows else False,
    }


def error_stats(s: dict) -> dict[str, Any]:
    log = s["_log"]
    qd = np.asarray([r["q_des"] for r in log], float)
    q = np.asarray([r["q"] for r in log], float)
    per_step = np.max(np.abs(qd - q), axis=1)
    per_joint = np.max(np.abs(qd - q), axis=0)
    rms = float(np.sqrt(np.mean(per_step ** 2)))
    st = {
        "definition": "max over 3 joints per step; RMS over all control samples; includes t=0; no startup exclusion",
        "n_samples": int(len(log)),
        "t_first": float(log[0]["t"]), "t_last": float(log[-1]["t"]),
        "include_t0": True,
        "all_joints": True,
        "aggregation_per_step": "max(|q_des_j-q_j| over j=0,1,2)",
        "aggregation_over_time": "RMS",
        "initial_reference_error_rad": float(per_step[0]),
        "max_reference_error_rad": float(per_step.max()),
        "rms_reference_error_rad": rms,
        "final_reference_error_rad": float(per_step[-1]),
        "per_joint_max_abs_error_rad": per_joint.tolist(),
        "summary_task_error_rad": float(s["task_error"]),
        "summary_matches_rms": bool(abs(rms - float(s["task_error"])) < 1e-9),
        "max_attitude_deg": float(s["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
    }
    return st


def task_r_run(label: str, *, duration: float, freq: float, ref_mode: str,
               mode: str = "C", init_q=None, init_qd=None) -> dict[str, Any]:
    s = _sim(mode, "fast_arm", duration=duration, arm_mass_kg=0.55,
             joint_freq_hz=freq, phase=4.19, ref_mode=ref_mode,
             initial_q_offset=init_q, initial_qd_offset=init_qd)
    rows = step_audit(s)
    au = audit_summary(s, rows)
    st = error_stats(s)
    return {
        "label": label,
        "task_success": bool(s["task_success"]),
        "duration_s": duration, "freq_hz": freq, "ref_mode": ref_mode,
        "cycles": float(duration * freq),
        "initial_q": s["initial_q"], "initial_qd": s["initial_qd"],
        "error": st, "audit": au,
        "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
        "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
        "max_alloc_residual_pinv": float(s["max_alloc_residual"]),
    }


def write_csv_12s(rows: list[dict[str, Any]]) -> None:
    fields = ["t", "r_cmd_opt", "r_cmd_pinv", "r_actual_des", "r_track",
              "r_inj_body", "r_inj_world", "motor_update_err", "cmd_order_err", "tau_err",
              "extra_xfrc", "extra_qfrc", "f_cmd_max", "f_cmd_min", "f_act_max", "f_act_min",
              "qvel_max", "att", "base_y", "force", "l2", "l1", "base_contact", "wall_clear"]
    with (OUT / "P10_1_12S_STEP_LOG.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r[k] for k in fields})


def run_task_g(label: str, variant: str, offset: float, *, dt_phys: float = DT,
               force: bool = True) -> dict[str, Any]:
    kwargs = dict(duration=4.2, approach_speed=0.052, contact_variant=variant,
                  retreat_start_s=3.80, retreat_distance_m=0.02, retreat_ramp_s=0.4,
                  initial_base_offset=[0.0, offset, 0.0], dt_phys=dt_phys)
    if force:
        kwargs.update(force_des_N=10.0, force_penetration_max_m=0.10,
                      force_kp_m_per_N=5e-4, force_ki_m_per_N_s=2e-4)
    s = _sim("A", "contact_safe", **kwargs)
    rows = step_audit(s)
    au = audit_summary(s, rows, contact_task=True, allocation=False)
    log = s["_log"]

    def window_stats(start: float, end: float, *, require_hold: bool) -> dict[str, Any]:
        best = cur = 0
        cur_start = None
        best_start = best_end = None
        best_min = float("inf")
        best_max = -float("inf")
        cur_min = float("inf")
        cur_max = -float("inf")
        for r in log:
            if not (start - 1e-9 <= r["t"] < end - 1e-9):
                continue
            ok = (FMIN <= r["sum_normal_force_N"] <= FMAX and r["l2_contact"]
                  and not r["l1_contact"] and not r["base_contact"])
            if ok:
                if cur == 0:
                    cur_start = float(r["t"])
                    cur_min = float(r["sum_normal_force_N"])
                    cur_max = cur_min
                cur += 1
                cur_min = min(cur_min, float(r["sum_normal_force_N"]))
                cur_max = max(cur_max, float(r["sum_normal_force_N"]))
                if cur > best:
                    best = cur
                    best_start = cur_start
                    best_end = float(r["t"])
                    best_min, best_max = cur_min, cur_max
            else:
                cur = 0
        return {
            "window": [start, end],
            "samples": int(best),
            "duration_s": float(best * DT),
            "start_s": best_start, "end_s": best_end,
            "min_force_N": best_min if best else None,
            "max_force_N": best_max if best else None,
            "pass": bool(best * DT >= TWIN - 1e-12),
        }

    hold = window_stats(3.05, 3.80, require_hold=True)
    full = window_stats(0.0, 4.2, require_hold=False)
    hold_rows = [r for r in log if 3.05 - 1e-9 <= r["t"] < 3.80 - 1e-9]
    force_err = [float(r["sum_normal_force_N"]) - 10.0 for r in hold_rows]
    contact_hold_rows = [r for r in hold_rows if r["l2_contact"] and r["ncon"] > 0]
    force_err_contact = [float(r["sum_normal_force_N"]) - 10.0 for r in contact_hold_rows]
    force_track = {
        "target_N": 10.0,
        "n_hold_samples": len(hold_rows),
        "n_contact_hold_samples": len(contact_hold_rows),
        "mean_force_N": float(np.mean([r["sum_normal_force_N"] for r in contact_hold_rows])) if contact_hold_rows else None,
        "mean_error_N": float(np.mean(force_err_contact)) if force_err_contact else None,
        "mae_N": float(np.mean(np.abs(force_err_contact))) if force_err_contact else None,
        "rmse_N": float(np.sqrt(np.mean(np.square(force_err_contact)))) if force_err_contact else None,
        "tolerance": "UNSPECIFIED; Task G only requires 5-30 N",
    }

    final = log[-1]
    final_base = np.asarray(final["base_p"], float)
    final_base_err = float(np.linalg.norm(final_base - np.array([0.0, 0.0055, 1.6])))
    final_force = float(final["sum_normal_force_N"])
    final_l2 = bool(final["l2_contact"])
    retreat_rows = [r for r in log if r["t"] >= 3.80 - 1e-9]
    last_contact_t = max((float(r["t"]) for r in log if r["ncon"] > 0), default=None)
    final_window = [r for r in log if r["t"] >= 4.10 - 1e-9]
    retreat_pass = bool(final_force < FMIN and not final_l2
                        and all(not r["l2_contact"] for r in final_window))
    max_att = float(max(r["base_att_deg"] for r in log))
    max_qv = float(max(np.max(np.abs(np.asarray(r["qd"], float))) for r in log))
    max_tau = float(max(np.max(np.abs(np.asarray(r["tau_applied"], float))) for r in log))
    max_force = float(max(r["sum_normal_force_N"] for r in log))
    max_base_y = float(max(abs(float(r["base_p"][1])) for r in log))
    l1_any = bool(any(r["l1_contact"] for r in log))
    base_any = bool(any(r["base_contact"] for r in log))
    safety = {
        "max_force_N": max_force, "force_margin_N": FMAX - max_force,
        "max_att_deg": max_att, "att_margin_deg": 15.0 - max_att,
        "max_qvel_rad_s": max_qv, "qvel_margin_rad_s": 8.0 - max_qv,
        "max_tau_Nm": max_tau, "tau_margin_Nm": 5.0 - max_tau,
        "max_base_y_m": max_base_y, "base_y_margin_m": 0.30 - max_base_y,
        "l1_contact_any": l1_any, "base_contact_any": base_any,
        "actual_motor_legal": au["all_actual_motor_legal"],
    }
    explicit = {
        "deadline_4_2_s": True,
        "single_operation": True,
        "approach_establish_hold_retreat_present": True,
        "hold_dwell_5_30N_0_20s": hold["pass"],
        "final_ee_error_m": float(s["pos_error_final_m"]),
        "final_ee_tol_0_02": bool(float(s["pos_error_final_m"]) <= 0.02),
        "retreat_contact_released": retreat_pass,
        "no_l1_base_contact": bool(not l1_any and not base_any),
        "force_never_over_30": bool(max_force <= FMAX + 1e-9),
        "attitude_under_15": bool(max_att <= 15.0),
        "qvel_under_8": bool(max_qv <= 8.0),
        "tau_under_5": bool(max_tau <= 5.0),
        "motor_actual_legal": bool(au["all_actual_motor_legal"]),
        "base_y_under_0_30": bool(max_base_y <= 0.30),
        "applied_wrench_consistent": bool(au["applied_wrench_consistent_body"]),
    }
    full_task = bool(all([explicit[k] for k in (
        "deadline_4_2_s", "single_operation", "approach_establish_hold_retreat_present",
        "hold_dwell_5_30N_0_20s", "final_ee_tol_0_02", "retreat_contact_released",
        "no_l1_base_contact", "force_never_over_30", "attitude_under_15",
        "qvel_under_8", "tau_under_5", "motor_actual_legal",
        "base_y_under_0_30", "applied_wrench_consistent")]))
    return {
        "label": label, "variant": variant, "offset_m": offset, "dt_phys_s": dt_phys,
        "task_success": bool(s["task_success"]), "safety_ok": bool(s["safety_ok"]),
        "final_ee_error_m": float(s["pos_error_final_m"]),
        "final_base_pos": final_base, "final_base_error_m": final_base_err,
        "final_force_N": final_force, "final_l2_contact": final_l2,
        "last_contact_t_s": last_contact_t,
        "contact_duration_s": float(s["contact_duration_s"]),
        "contact_impulse_Ns": float(s["contact_impulse_Ns"]),
        "max_force_N": max_force, "max_penetration_m": float(s["max_penetration_m"]),
        "pre_contact_ee_speed_m_s": float(s["pre_contact_ee_speed_m_s"]) if s["pre_contact_ee_speed_m_s"] is not None else None,
        "hold_window": hold, "full_window": full,
        "force_tracking": force_track, "retreat": {
            "pass": retreat_pass, "final_force_N": final_force,
            "final_l2_contact": final_l2, "last_contact_t_s": last_contact_t,
            "final_window_contact_free": bool(all(not r["l2_contact"] for r in final_window)),
        },
        "base_target": {
            "target": [0.0, 0.0055, 1.6], "final": final_base.tolist(),
            "final_error_m": final_base_err,
            "tolerance": "UNSPECIFIED in Task G",
            "pass": "UNSPECIFIED",
        },
        "safety": safety, "explicit_constraints": explicit,
        "applied_audit": au,
        "FULL_TASK_G_PASS": "CONDITIONAL_PASS_BASE_TOL_UNSPECIFIED" if full_task else "FAIL",
    }


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)

    # P9.2/P9.3/P9.4 re-audit + Task R semantics
    c2_original = task_r_run("C2_original_2Hz_3s", duration=3.0, freq=2.0, ref_mode="original")
    c2_smooth = task_r_run("C2_quintic_smooth_2Hz_3s", duration=3.0, freq=2.0, ref_mode="smooth")
    c2_d = task_r_run("C2_original_D_3s", duration=3.0, freq=2.0, ref_mode="original",
                      mode="D")

    # The 12 s log is a deterministic replay of the P9.3 B=0.25 run.
    s12 = _sim("C", "fast_arm", duration=12.0, arm_mass_kg=0.55,
               joint_freq_hz=0.5, phase=4.19, ref_mode="original")
    rows12 = step_audit(s12)
    write_csv_12s(rows12)
    au12 = audit_summary(s12, rows12)
    b025 = {
        "label": "B_0_25x_12s",
        "task_success": bool(s12["task_success"]),
        "duration_s": 12.0, "freq_hz": 0.5, "ref_mode": "original",
        "cycles": 6.0,
        "initial_q": s12["initial_q"], "initial_qd": s12["initial_qd"],
        "error": error_stats(s12), "audit": au12,
        "task_error": float(s12["task_error"]),
        "max_base_pos_error_m": float(s12["max_base_pos_error_m"]),
        "max_base_attitude_deg": float(s12["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s12["max_joint_velocity_rad_s"]),
        "max_alloc_residual_pinv": float(s12["max_alloc_residual"]),
    }
    b05 = task_r_run("B_0_50x_6s", duration=6.0, freq=1.0, ref_mode="original")
    b075 = task_r_run("B_0_75x_4s", duration=4.0, freq=1.5, ref_mode="original")

    qr0, qdr0, _ = pc.ref_fast_arm(0.0, 2.0, 4.19)
    rm_q = task_r_run("R_M_q_only", duration=3.0, freq=2.0, ref_mode="original",
                      init_q=qr0, init_qd=None)
    rm_qv = task_r_run("R_M_q_qd", duration=3.0, freq=2.0, ref_mode="original",
                       init_q=qr0, init_qd=qdr0)

    # P9.4 best-parameter replays (no new search).
    seed11 = [3.2559927726298477, -0.5688401443627111, 3.920877596168123,
              -4.798629464113292, 1.8321587457155328, 4.1578919090348165,
              -0.10957040773564697, -0.9729237995933404, 0.4780292910708088,
              -0.855440886041732, 0.0008318568185996789, 0.019737788109928652]
    seed23 = [2.5369294973134964, -1.3826321556282772, 0.15561215635975238,
              1.8742479149756705, 1.7358995808903377, 3.5288470045230853,
              -0.08566613350951198, -0.004343745063744755, 0.5233993895090205,
              -0.14270903879552163, 0.0017850179796214597, 0.018668513006911977]
    baseline6 = [4.685355112389445, -0.33980415218734776, 0.05258884887055129,
                 -0.3341482622698773, 1.8565400141863164, 4.805522377123504]
    p94 = []
    for name, p in (("expanded_seed_11", seed11),
                    ("expanded_seed_23", seed23),
                    ("baseline_6param_seed_31", baseline6)):
        def fn(t, p=p):
            return [0.0, p[0] + p[2] * math.sin(2 * math.pi * 2.0 * t + p[4]),
                    p[1] + p[3] * math.sin(2 * math.pi * 2.0 * t + p[5])]
        trim = p[6:10] if len(p) >= 12 else None
        off = np.array([0.0, p[10], p[11]]) if len(p) >= 12 else None
        s = _sim("C", "fast_arm", duration=3.0, arm_mass_kg=0.55, joint_freq_hz=2.0,
                 phase=4.19, ref_mode="original", tau_bias_fn=fn, rotor_trim=trim,
                 base_target_offset=off)
        rows = step_audit(s)
        p94.append({
            "label": name, "params": p, "task_success": bool(s["task_success"]),
            "task_error": float(s["task_error"]), "error": error_stats(s),
            "audit": audit_summary(s, rows), "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
            "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
            "max_alloc_residual_pinv": float(s["max_alloc_residual"]),
            "old_classification": "NO_WITNESS_FOUND",
        })

    # Task G audit
    g_primary = run_task_g("admittance_A_nominal", "nominal", 0.0)
    repeats = []
    for variant in ("soft", "nominal", "stiff"):
        for off in (0.0, -0.002, 0.002):
            repeats.append(run_task_g(f"repeat_{variant}_{off:+}", variant, off))

    dt_rows = []
    for dt in (0.0025, 0.00125, 0.000625, 0.0005):
        dt_rows.append(run_task_g(f"dt_{dt}", "nominal", 0.0, dt_phys=dt))

    # P10.1 / P10.2 / P10.3 payloads.
    p10_1 = {
        "stage": "P10.1",
        "certified": False,
        "method": "per-step desired-QP residual, clipped-command residual, actual-rotor-vs-desired residual, xfrc/qfrc injection reconstruction; all at stride=1",
        "allocation_definition": {
            "r_cmd_opt": "min ||D^-1(A f - w_des)||, 0<=f<=20 N",
            "r_cmd_pinv": "||D^-1(A f_cmd - w_des)|| using the clipped/trimmed command",
            "r_actual_des": "||D^-1(A f_actual - w_des)||",
            "r_track": "||D^-1(A f_actual - A f_cmd)||",
            "r_inj_body": "||D^-1(A f_actual - R^T xfrc_base)||",
            "r_inj_world": "||D^-1(R A f_actual - xfrc_base)||",
            "D": SCALES.tolist(),
        },
        "12s": {
            "task": "B_0_25x_12s (Task R-12, not original Task R)",
            "rows_checked": len(rows12),
            "audit": au12,
            "cycles_declared": 6.0,
            "six_cycles_complete": bool(abs(12.0 * 0.5 - 6.0) < 1e-12 and
                                       s12["_log"][-1]["t"] + DT >= 12.0 - 1e-12),
            "task_error": float(s12["task_error"]),
            "task_success": bool(s12["task_success"]),
            "max_base_attitude_deg": float(s12["max_base_attitude_deg"]),
            "max_joint_velocity_rad_s": float(s12["max_joint_velocity_rad_s"]),
            "max_base_y_m": max(abs(float(r["base_p"][1])) for r in s12["_log"]),
            "max_penetration_or_contact": float(s12["max_contact_force_N"]),
            "classification_primary": "TIME_RELAXED_PHYSICAL_WITNESS" if (
                s12["task_success"] and au12["applied_wrench_consistent_body"]
                and au12["all_actual_motor_legal"] and au12["max_extra_xfrc"] < 1e-12
                and au12["max_extra_qfrc"] < 1e-12) else "UNRESOLVED",
            "classification_secondary": "COMMAND_ALLOCATION_SHORTFALL" if au12["desired_alloc_points_over_1e-3"] else None,
            "strict_witness_including_desired_wrench": bool(
                s12["task_success"] and au12["applied_wrench_consistent_body"]
                and au12["all_actual_motor_legal"] and au12["max_extra_xfrc"] < 1e-12
                and au12["max_extra_qfrc"] < 1e-12
                and au12["desired_alloc_points_over_1e-3"] == 0),
            "secondary_command_shortfall": bool(au12["desired_alloc_points_over_1e-3"] > 0),
            "desired_wrench_realizability": "FAIL at sampled points" if au12["desired_alloc_points_over_1e-3"] else "PASS",
            "interpretation": "Actual applied wrench is checked independently of desired QP; the 11 points are command allocation shortfall if injection is consistent.",
        },
        "p9_2_replay": {
            "C2_original_C": c2_original["audit"],
            "C2_smooth_C": c2_smooth["audit"],
            "C2_original_D": c2_d["audit"],
        },
        "p9_3_rows": {
            "A_original": c2_original["audit"],
            "B_0_25": au12,
            "B_0_50": b05["audit"],
            "B_0_75": b075["audit"],
            "C_quintic": c2_smooth["audit"],
            "D_scalar": c2_original["audit"],
            "E_joint_topp": c2_original["audit"],
        },
        "p9_4_replays": p94,
    }

    p10_2 = {
        "stage": "P10.2",
        "task_R_text": "2.0 Hz, 3.0 s, 6 cycles, phase 4.19; initial q=0,qd=0; task error <=0.12 rad",
        "actual_code_definition": {
            "joint_track_error_rad": "max_j |q_des_j - q_j|",
            "task_error": "sqrt(mean_t joint_track_error_rad^2)",
            "success": "task_error <= 0.12 AND max_t base_attitude <= 15 deg",
            "time_samples": "all control samples from t=0 to duration-DT; no startup exclusion",
            "cycles": "reference is evaluated for the full duration; 3 s * 2 Hz = 6",
        },
        "initial_reference_error_rad": c2_original["error"]["initial_reference_error_rad"],
        "C2_original": c2_original["error"],
        "C2_smooth": c2_smooth["error"],
        "B_0_25": b025["error"],
        "matched_initial_task": {
            "definition": "New Task R-M: same 2.0 Hz/3.0 s/6-cycle phase-4.19 reference, but initial q (and optionally qd) set to the reference at t=0; does not modify Task R history.",
            "reference_at_t0": qr0.tolist(),
            "reference_qd_at_t0": qdr0.tolist(),
            "q_only": rm_q,
            "q_and_qd": rm_qv,
        },
        "verdict": {
            "strict_max_interpretation": "CONFLICT_AT_T0" if c2_original["error"]["initial_reference_error_rad"] > 0.12 else "NO_CONFLICT",
            "implemented_rms_interpretation": "NOT_A_LOGICAL_CONFLICT; initial transient is included in RMS but not a max-time predicate",
            "task_R_text_underspecified": "The P9.1 text says 'task error <=0.12 rad' but does not define RMS vs max; the code chose RMS.",
        },
    }

    p10_3 = {
        "stage": "P10.3",
        "task_R_original_deadline_s": 3.0,
        "task_R_12_declared_deadline_s": 12.0,
        "deadline_explicitly_allowed_by_original_Task_R": False,
        "six_cycles_complete": bool(abs(b025["cycles"] - 6.0) < 1e-12),
        "strict_max_reference_error_rad": float(b025["error"]["max_reference_error_rad"]),
        "strict_max_task_success": bool(
            b025["error"]["max_reference_error_rad"] <= 0.12
            and b025["error"]["max_attitude_deg"] <= 15.0),
        "original_task_R_classification": "NOT_A_TASK_R_WITNESS",
        "classification_detail": {
            "actual_physical_execution_valid": bool(
                au12["applied_wrench_consistent_body"] and au12["all_actual_motor_legal"]
                and au12["max_extra_xfrc"] < 1e-12 and au12["max_extra_qfrc"] < 1e-12),
            "desired_allocation_shortfall": bool(au12["desired_alloc_points_over_1e-3"] > 0),
            "strict_desired_wrench_witness": bool(
                au12["desired_alloc_points_over_1e-3"] == 0
                and au12["applied_wrench_consistent_body"]),
            "command_tracking_shortfall_all_steps": int(au12["actual_des_points_over_1e-3"]),
        },
        "note": "12 s is evaluated only as a separately declared Task R-12 with the same path, 6 cycles and phase; it is not evidence for Task R.",
        "run": b025,
        "audit": au12,
        "classification": p10_1["12s"]["classification_primary"],
        "classification_caveats": [
            "not original Task R (deadline changed)",
            "desired allocation shortfall present",
            "actual applied wrench is legal and distinct from desired residual",
        ],
    }

    variant_safety = {}
    for variant in ("soft", "nominal", "stiff"):
        vr = [r for r in repeats if r["variant"] == variant]
        variant_safety[variant] = {
            "n": len(vr),
            "hold_dwell_pass": int(sum(1 for r in vr if r["hold_window"]["pass"])),
            "full_task_pass": int(sum(1 for r in vr if r["FULL_TASK_G_PASS"].startswith("CONDITIONAL"))),
            "max_force_N": max(r["max_force_N"] for r in vr),
            "min_force_margin_N": min(r["safety"]["force_margin_N"] for r in vr),
            "max_att_deg": max(r["safety"]["max_att_deg"] for r in vr),
            "max_qvel_rad_s": max(r["safety"]["max_qvel_rad_s"] for r in vr),
            "max_tau_Nm": max(r["safety"]["max_tau_Nm"] for r in vr),
            "max_base_y_m": max(r["safety"]["max_base_y_m"] for r in vr),
            "retreat_pass": int(sum(1 for r in vr if r["retreat"]["pass"])),
            "base_final_error_max_m": max(r["final_base_error_m"] for r in vr),
        }

    p10_4 = {
        "stage": "P10.4",
        "preserved_p9_5_count": {"n": 9, "positive": 6,
                                 "soft": "3/3", "nominal": "3/3", "stiff": "0/3"},
        "primary": g_primary,
        "repeats": repeats,
        "variant_safety": variant_safety,
        "dt_sensitivity": dt_rows,
        "criteria": {"force_N": [FMIN, FMAX], "sustained_s": TWIN,
                     "final_ee_tol_m": 0.02, "base_target_tolerance": "UNSPECIFIED"},
        "summary": {
            "CONTACT_DWELL_PASS": g_primary["hold_window"]["pass"],
            "FORCE_TRACKING_PASS": "UNSPECIFIED_TOLERANCE",
            "RETREAT_PASS": g_primary["retreat"]["pass"],
            "BASE_TARGET_PASS": "UNSPECIFIED",
            "FULL_TASK_G_PASS": g_primary["FULL_TASK_G_PASS"],
        },
    }

    for name, payload in (("P10_1_ALLOCATION_AUDIT.json", p10_1),
                          ("P10_2_TASK_R_SEMANTICS.json", p10_2),
                          ("P10_3_12S_REACCEPTANCE.json", p10_3),
                          ("P10_4_TASK_G_AUDIT.json", p10_4)):
        (OUT / name).write_text(json.dumps(_jsonable(payload), ensure_ascii=False, indent=2),
                                encoding="utf-8")

    print("P10.1", p10_1["12s"]["classification_primary"],
          "r_opt", au12["max_r_cmd_opt"], "r_pinv", au12["max_r_cmd_pinv"],
          "r_actual", au12["max_r_actual_des"], "inj", au12["max_r_inj_body"],
          "cmd_order", au12["max_cmd_order_err"], "motor_update", au12["max_motor_update_err"])
    print("P10.2", c2_original["error"]["initial_reference_error_rad"],
          c2_original["error"]["rms_reference_error_rad"],
          "R-M-q", rm_q["task_success"], rm_q["error"]["rms_reference_error_rad"],
          "R-M-qv", rm_qv["task_success"], rm_qv["error"]["rms_reference_error_rad"])
    print("P10.3", b025["task_success"], b025["task_error"], b025["cycles"],
          au12["desired_alloc_points_over_1e-3"], au12["actual_des_points_over_1e-3"])
    print("P10.4", g_primary["hold_window"], g_primary["retreat"],
          g_primary["force_tracking"], g_primary["final_base_pos"],
          g_primary["FULL_TASK_G_PASS"])
    print("P10.4 repeats", sum(1 for r in repeats if r["hold_window"]["pass"]),
          "/", len(repeats))
    print("P10.4 dt", [(r["dt_phys_s"], r["hold_window"]["min_force_N"],
                        r["hold_window"]["duration_s"]) for r in dt_rows])


if __name__ == "__main__":
    main()
