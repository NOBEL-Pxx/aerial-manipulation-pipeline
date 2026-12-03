"""P9 unified dynamic feasibility checker for the MuJoCo FRA prototype.

The checker works on a logged trajectory. It does not re-simulate and does not
claim feasibility from a finite search: it reports worst-case margins for the
actual-allocation matrix, motor bounds/dynamics, joint bounds, base envelope
and contact pairs.
"""
from __future__ import annotations

from typing import Any

import numpy as np
from scipy.optimize import lsq_linear

import fra_lib as fl

MOTOR_MAX_N = 20.0
JOINT_TAU_MAX_NM = 5.0
JOINT_QVEL_MAX_RAD_S = 8.0
ATT_HARD_DEG = 15.0
ATT_ADVISORY_DEG = 10.0
BASE_Y_MAX_M = 0.30
WALL_CLEAR_MIN_M = 0.005
CONTACT_FORCE_MAX_N = 30.0
# Normalisation used only to compare force and moment rows in the least-squares
# allocation residual; it is not a feasibility threshold.
ALLOC_SCALES = np.array([20.0, 15.0, 15.0, 15.0], float)


def alloc_residual(mix_des: np.ndarray) -> float:
    """Minimum normalised residual of A t = w with 0 <= t_i <= 20 N."""
    w = np.asarray(mix_des, float) / ALLOC_SCALES
    A = fl.A_MIX / ALLOC_SCALES[:, None]
    sol = lsq_linear(A, w, bounds=(0.0, MOTOR_MAX_N), lsmr_tol="auto", max_iter=200)
    return float(np.linalg.norm(A @ sol.x - w))


def _worst(record: dict[str, Any], key: str, value: float, t: float, mode: str = "max") -> None:
    if key not in record:
        record[key] = {"value": float(value), "t_s": float(t)}
        return
    old = record[key]["value"]
    if (mode == "max" and value > old) or (mode == "min" and value < old):
        record[key] = {"value": float(value), "t_s": float(t)}


def check_log(rows: list[dict[str, Any]], *, contact_task: bool = False,
              stride: int = 4) -> dict[str, Any]:
    if not rows:
        return {"valid": False, "reason": "empty log"}
    check_rows = rows[::max(1, stride)]
    worst: dict[str, Any] = {}
    violations = {
        "motor_bounds": 0, "joint_torque": 0, "joint_velocity_hard": 0,
        "attitude_hard": 0, "base_y": 0, "wall_clearance": 0,
        "base_contact": 0, "l1_contact": 0, "contact_force": 0,
        "allocation": 0,
    }
    first = {}
    max_alloc = 0.0
    for r in check_rows:
        t = float(r["t"])
        thrust = np.asarray(r.get("thrust_actual", r.get("actual_thrust_N")), float)
        cmd = np.asarray(r["thrust_cmd"], float)
        tau = np.asarray(r.get("tau_applied", r["tau_cmd"]), float)
        qd = np.asarray(r["qd"], float)
        att = float(r["base_att_deg"])
        pos = np.asarray(r["base_p"], float)
        _worst(worst, "motor_actual_max_N", float(thrust.max()), t, "max")
        _worst(worst, "motor_actual_min_N", float(thrust.min()), t, "min")
        _worst(worst, "motor_command_max_N", float(cmd.max()), t, "max")
        _worst(worst, "motor_command_lag_N", float(np.max(np.abs(cmd - thrust))), t, "max")
        _worst(worst, "joint_torque_abs_max_Nm", float(np.max(np.abs(tau))), t, "max")
        _worst(worst, "joint_velocity_abs_max_rad_s", float(np.max(np.abs(qd))), t, "max")
        _worst(worst, "base_attitude_deg", att, t, "max")
        _worst(worst, "base_pos_error_m", float(r["base_pos_err_m"]), t, "max")
        _worst(worst, "base_y_abs_m", float(abs(pos[1])), t, "max")
        _worst(worst, "wall_clearance_min_m", float(r["min_wall_clearance_m"]), t, "min")
        _worst(worst, "contact_normal_max_N", float(r["max_normal_force_N"]), t, "max")

        d = r["mix_des"]
        ar = alloc_residual(np.asarray(d, float))
        max_alloc = max(max_alloc, ar)
        _worst(worst, "alloc_qp_residual", ar, t, "max")

        if np.any(thrust > MOTOR_MAX_N + 1e-6) or np.any(thrust < -1e-6):
            violations["motor_bounds"] += 1
        if np.any(np.abs(tau) > JOINT_TAU_MAX_NM + 1e-6):
            violations["joint_torque"] += 1
        if np.any(np.abs(qd) > JOINT_QVEL_MAX_RAD_S + 1e-6):
            violations["joint_velocity_hard"] += 1
        if att > ATT_HARD_DEG:
            violations["attitude_hard"] += 1
        if abs(pos[1]) > BASE_Y_MAX_M:
            violations["base_y"] += 1
        if float(r["min_wall_clearance_m"]) < WALL_CLEAR_MIN_M and not contact_task:
            violations["wall_clearance"] += 1
        if bool(r["base_contact"]):
            violations["base_contact"] += 1
        if bool(r["l1_contact"]):
            violations["l1_contact"] += 1
        if contact_task and float(r["max_normal_force_N"]) > CONTACT_FORCE_MAX_N:
            violations["contact_force"] += 1
        if ar > 1e-3:
            violations["allocation"] += 1

        for name, cond in (
            ("first_motor_bound_violation", bool(np.any(thrust > MOTOR_MAX_N + 1e-6) or np.any(thrust < -1e-6))),
            ("first_joint_torque_violation", bool(np.any(np.abs(tau) > JOINT_TAU_MAX_NM + 1e-6))),
            ("first_joint_velocity_hard", bool(np.any(np.abs(qd) > JOINT_QVEL_MAX_RAD_S + 1e-6))),
            ("first_attitude_hard", att > ATT_HARD_DEG),
            ("first_base_contact", bool(r["base_contact"])),
            ("first_l1_contact", bool(r["l1_contact"])),
            ("first_contact_force", contact_task and float(r["max_normal_force_N"]) > CONTACT_FORCE_MAX_N),
            ("first_alloc_nonzero", ar > 1e-3),
        ):
            if name not in first and cond:
                first[name] = t

    margins = {
        "motor_min_margin_N": min(float(MOTOR_MAX_N - worst["motor_actual_max_N"]["value"]),
                                  float(worst["motor_actual_min_N"]["value"])),
        "joint_torque_margin_Nm": JOINT_TAU_MAX_NM - worst["joint_torque_abs_max_Nm"]["value"],
        "joint_velocity_hard_margin_rad_s": JOINT_QVEL_MAX_RAD_S - worst["joint_velocity_abs_max_rad_s"]["value"],
        "attitude_hard_margin_deg": ATT_HARD_DEG - worst["base_attitude_deg"]["value"],
        "base_y_margin_m": BASE_Y_MAX_M - worst["base_y_abs_m"]["value"],
        "wall_clearance_margin_m": worst["wall_clearance_min_m"]["value"] - WALL_CLEAR_MIN_M,
        "contact_force_margin_N": CONTACT_FORCE_MAX_N - worst["contact_normal_max_N"]["value"],
        "alloc_qp_margin": 1e-3 - worst["alloc_qp_residual"]["value"],
    }
    return {
        "valid": True,
        "checked_rows": len(check_rows),
        "stride": stride,
        "worst": worst,
        "margins": margins,
        "violation_step_counts": violations,
        "first_violations_s": first,
        "max_alloc_qp_residual": float(max_alloc),
        "interpretation": "finite sample of the logged run; no finite-search infeasibility claim",
    }
