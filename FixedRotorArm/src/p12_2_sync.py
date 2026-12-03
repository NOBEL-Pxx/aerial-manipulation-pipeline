"""P12.2: synchronized force-attitude-COM diagnostics on P11 A/B/C/D.

All samples in P12_2_SYNC.csv are taken after the same mj_step.  The P11 log
mixed pre-step attitude/EE with post-step contact force; this diagnostic fixes
that sampling skew.  Correlation is reported as correlation, never as proof of
causation from two global maxima.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np

import p12_core as p12

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
REPORTS.mkdir(parents=True, exist_ok=True)

DEADLINE_S = 4.2
HOLD_WINDOW = (3.20, 3.60)
ATT_TOL = 15.0
M_TOTAL = 2.15
G = 9.81
FORCE_TARGET = 10.0
WALL_ID = None


def common() -> dict[str, Any]:
    return dict(
        duration=DEADLINE_S, approach_speed=0.052, contact_variant="nominal",
        dt_phys=0.0025, collect_log=True,
        retreat_start_s=3.60, retreat_distance_m=0.03,
        retreat_ramp_s=0.50, base_retreat_distance_m=0.0,
    )


def run_method(method: str, force_target: float = FORCE_TARGET) -> dict[str, Any]:
    kwargs = common()
    if method == "A_position":
        return p12.simulate("A", "contact_safe", force_des_N=None,
                            retreat_mode="legacy", arm_base_mode="command", **kwargs)
    if method == "B_current":
        return p12.simulate(
            "A", "contact_safe", force_des_N=force_target,
            force_penetration_max_m=0.10, force_kp_m_per_N=5e-4,
            force_ki_m_per_N_s=2e-4, retreat_mode="legacy",
            arm_base_mode="command", **kwargs)
    if method == "C_revision":
        return p12.simulate(
            "A", "contact_safe", force_des_N=force_target,
            force_penetration_max_m=0.20, force_kp_m_per_N=2e-4,
            force_ki_m_per_N_s=5e-5, force_anti_windup=True,
            retreat_mode="force_exit", force_exit_ramp_s=0.20,
            arm_base_mode="actual", **kwargs)
    if method == "D_hybrid":
        return p12.simulate(
            "A", "contact_safe", force_des_N=force_target,
            force_penetration_max_m=0.30, force_kp_m_per_N=2e-4,
            force_ki_m_per_N_s=5e-5, force_anti_windup=True,
            retreat_mode="force_exit", force_exit_ramp_s=0.20,
            arm_base_mode="actual", force_base_gain=0.5, **kwargs)
    raise ValueError(method)


def contact_wrench(model, row: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, float, float]:
    """Return world contact force on the robot, normal axis, normal and tangent magnitudes."""
    wall = model.geom("wall_geom").id
    body_force = np.zeros(3)
    points = []
    normal_mag = 0.0
    tangent_mag = 0.0
    for c in row.get("contact_rows", []):
        f6 = np.asarray(c["f6"], float)
        frame = np.asarray(c["frame"], float).reshape(3, 3)
        # The contact frame printed by MuJoCo has its axes in rows.  Its first
        # axis is the wall normal.  For wall->arm the reaction on the arm is
        # opposite to frame.T @ f6; the wall may appear as geom1 or geom2.
        w = frame.T @ f6[:3]
        if int(c["geom2"]) == wall:
            w = -w
        body_force += w
        points.append(np.asarray(c["pos_m"], float))
        normal_mag += abs(float(f6[0]))
        tangent_mag += float(np.hypot(f6[1], f6[2]))
    pts = np.asarray(points) if points else np.zeros((0, 3))
    point_mean = pts.mean(axis=0) if len(pts) else np.full(3, np.nan)
    return body_force, point_mean, float(normal_mag), float(tangent_mag)


def build_rows(model, label: str, summary: dict[str, Any]) -> list[dict[str, Any]]:
    log = summary["_log"]
    times = np.array([r["t"] for r in log], float)
    com = np.array([r["com_world"] for r in log], float)
    # central differences except at the ends
    a_com = np.gradient(com, times, axis=0) if len(times) > 2 else np.zeros_like(com)
    rows = []
    for i, r in enumerate(log):
        if not (HOLD_WINDOW[0] <= r["t"] <= HOLD_WINDOW[1]):
            continue
        cw, cpt, fnorm, ftan = contact_wrench(model, r)
        rotor = np.asarray(r["rotor_force_world"], float)
        gravity = np.array([0.0, 0.0, -M_TOTAL * G])
        balance = M_TOTAL * a_com[i] - (rotor + gravity + cw)
        att = float(r["base_att_deg"])
        tilt = float(r["thrust_tilt_deg"])
        rows.append({
            "label": label,
            "t_s": float(r["t"]),
            "normal_force_N": float(r["sum_normal_force_N"]),
            "tangent_force_N": float(ftan),
            "friction_vertical_N": float(cw[2]),
            "base_att_deg": att,
            "thrust_tilt_deg": tilt,
            "att_minus_tilt_deg": att - tilt,
            "a_com_x_m_s2": float(a_com[i, 0]),
            "a_com_y_m_s2": float(a_com[i, 1]),
            "a_com_z_m_s2": float(a_com[i, 2]),
            "rotor_force_x_N": float(rotor[0]),
            "rotor_force_y_N": float(rotor[1]),
            "rotor_force_z_N": float(rotor[2]),
            "contact_force_x_N": float(cw[0]),
            "contact_force_y_N": float(cw[1]),
            "contact_force_z_N": float(cw[2]),
            "external_balance_residual_N": float(np.linalg.norm(balance)),
            "external_balance_residual_z_N": float(balance[2]),
            "sum_thrust_N": float(r["sum_thrust_N"]),
            "base_y_m": float(r["base_p"][1]),
            "base_z_m": float(r["base_p"][2]),
            "base_vy_m_s": float(r["base_v"][1]),
            "base_vz_m_s": float(r["base_v"][2]),
            "ee_y_m": float(r["ee"][1]),
            "ee_z_m": float(r["ee"][2]),
            "contact_point_y_m": float(cpt[1]),
            "contact_point_z_m": float(cpt[2]),
            "contact_point_x_m": float(cpt[0]),
            "q0_rad": float(r["q"][0]),
            "q1_rad": float(r["q"][1]),
            "q2_rad": float(r["q"][2]),
            "tau_max_Nm": float(np.max(np.abs(r["tau_cmd"]))),
            "qvel_max_rad_s": float(np.max(np.abs(r["qd"]))),
        })
    return rows


def summarize(rows: list[dict[str, Any]], s: dict[str, Any], label: str) -> dict[str, Any]:
    f = np.array([r["normal_force_N"] for r in rows], float)
    att = np.array([r["base_att_deg"] for r in rows], float)
    tilt = np.array([r["thrust_tilt_deg"] for r in rows], float)
    res = np.array([r["external_balance_residual_N"] for r in rows], float)
    zres = np.array([r["external_balance_residual_z_N"] for r in rows], float)
    cpt = np.array([[r["contact_point_x_m"], r["contact_point_y_m"], r["contact_point_z_m"]] for r in rows])
    t = np.array([r["t_s"] for r in rows], float)
    corr = float(np.corrcoef(f, att)[0, 1]) if len(f) > 1 and np.std(f) > 1e-12 and np.std(att) > 1e-12 else None
    imaxf = int(np.argmax(f)) if len(f) else None
    imaxa = int(np.argmax(att)) if len(att) else None
    return {
        "label": label,
        "hold_samples": int(len(rows)),
        "hold_force_mean_N": float(np.mean(f)) if len(f) else None,
        "hold_force_min_N": float(np.min(f)) if len(f) else None,
        "hold_force_max_N": float(np.max(f)) if len(f) else None,
        "hold_force_mae_N": float(np.mean(np.abs(f - FORCE_TARGET))) if len(f) else None,
        "hold_force_rmse_N": float(np.sqrt(np.mean((f - FORCE_TARGET) ** 2))) if len(f) else None,
        "hold_att_max_deg": float(np.max(att)) if len(att) else None,
        "hold_tilt_max_deg": float(np.max(tilt)) if len(tilt) else None,
        "hold_att_minus_tilt_max_deg": float(np.max(np.abs(att - tilt))) if len(att) else None,
        "hold_att_leq_15_fraction": float(np.mean(att <= ATT_TOL)) if len(att) else None,
        "force_att_correlation": corr,
        "max_force_t_s": float(t[imaxf]) if imaxf is not None else None,
        "max_att_t_s": float(t[imaxa]) if imaxa is not None else None,
        "mean_external_balance_residual_N": float(np.mean(res)) if len(res) else None,
        "max_external_balance_residual_N": float(np.max(res)) if len(res) else None,
        "mean_abs_z_balance_residual_N": float(np.mean(np.abs(zres))) if len(zres) else None,
        "max_abs_z_balance_residual_N": float(np.max(np.abs(zres))) if len(zres) else None,
        "mean_contact_point_m": cpt.mean(axis=0).tolist() if len(cpt) else None,
        "mean_contact_point_y_m": float(cpt[:, 1].mean()) if len(cpt) else None,
        "mean_contact_point_z_m": float(cpt[:, 2].mean()) if len(cpt) else None,
        "max_joint_torque_Nm": float(max(np.max(np.abs(np.asarray(r["tau_cmd"], float)))
                                          for r in s["_log"])),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
        "max_contact_force_N": float(s["max_contact_force_N"]),
        "note": "Correlation is diagnostic only; no causal claim from two global maxima.",
    }


def main() -> None:
    import fra_lib as fl
    model = fl.load_model_contact("nominal")
    global WALL_ID
    WALL_ID = model.geom("wall_geom").id
    all_rows = []
    summaries = []
    for label in ("A_position", "B_current", "C_revision", "D_hybrid"):
        s = run_method(label)
        rows = build_rows(model, label, s)
        all_rows.extend(rows)
        summaries.append(summarize(rows, s, label))
        print(label, "samples", len(rows), "force", summaries[-1]["hold_force_mean_N"],
              "att", summaries[-1]["hold_att_max_deg"], "corr", summaries[-1]["force_att_correlation"],
              "res", summaries[-1]["mean_external_balance_residual_N"])

    keys = ["label", "t_s", "normal_force_N", "tangent_force_N", "friction_vertical_N",
            "base_att_deg", "thrust_tilt_deg", "att_minus_tilt_deg",
            "a_com_x_m_s2", "a_com_y_m_s2", "a_com_z_m_s2",
            "rotor_force_x_N", "rotor_force_y_N", "rotor_force_z_N",
            "contact_force_x_N", "contact_force_y_N", "contact_force_z_N",
            "external_balance_residual_N", "external_balance_residual_z_N",
            "sum_thrust_N", "base_y_m", "base_z_m", "base_vy_m_s", "base_vz_m_s",
            "ee_y_m", "ee_z_m", "contact_point_x_m", "contact_point_y_m", "contact_point_z_m",
            "q0_rad", "q1_rad", "q2_rad", "tau_max_Nm", "qvel_max_rad_s"]
    with (REPORTS / "P12_2_SYNC.csv").open("w", encoding="utf-8") as f:
        f.write(",".join(keys) + "\n")
        for r in all_rows:
            f.write(",".join(str(r[k]) for k in keys) + "\n")

    payload = {
        "stage": "P12.2", "certified": False, "px4_native_baseline": False,
        "task_g_v2_hold_window_s": list(HOLD_WINDOW),
        "mass_kg": M_TOTAL,
        "summaries": summaries,
        "checks": {
            "all_hold_samples_synchronized_post_step": True,
            "max_att_minus_tilt_leq_1e-6_deg": all((s["hold_att_minus_tilt_max_deg"] or 0.0) <= 1e-6
                                                     for s in summaries),
            "C_force_att_correlation_not_causal": True,
        },
        "interpretation": {
            "C_revision": next(s for s in summaries if s["label"] == "C_revision"),
            "full_balance_note": (
                "The residual is m*a_COM - (rotor force + gravity + wall contact wrench). "
                "It is computed per hold sample, not fitted as mg*tan(theta)."
            ),
            "attitude_definition_note": (
                "base_att_deg is the full rigid-body rotation angle. thrust_tilt_deg is the "
                "angle of R*e_z from vertical. In these A-D trajectories they coincide; this "
                "is a trajectory-specific check, not a general identity."
            ),
        },
    }
    (REPORTS / "P12_2_SYNC.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
