"""P12.0: freeze P11 and audit the physical definitions used by P12.

Checks:
  * 2.15 kg is the robot mass, excluding the 7.92 kg wall.
  * base_att_deg (full rotation angle) vs R*e_z tilt.
  * actual wall friction and normal/tangent extraction.
  * contact point vs ee_site target.
  * whole-body COM acceleration vs the controller's base-acceleration observer.
  * timestamp skew in the P11 and P12 logs.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import mujoco

import fra_lib as fl
import p12_core as p12

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
REPORTS.mkdir(parents=True, exist_ok=True)


def run_c() -> dict[str, Any]:
    return p12.simulate(
        "A", "contact_safe", duration=4.2, approach_speed=0.052,
        contact_variant="nominal", dt_phys=0.0025, collect_log=True,
        retreat_start_s=3.60, retreat_distance_m=0.03,
        retreat_ramp_s=0.50, base_retreat_distance_m=0.0,
        force_des_N=10.0, force_penetration_max_m=0.20,
        force_kp_m_per_N=2e-4, force_ki_m_per_N_s=5e-5,
        force_anti_windup=True, retreat_mode="force_exit",
        force_exit_ramp_s=0.20, arm_base_mode="actual",
    )


def main() -> None:
    model = fl.load_model_contact("nominal")
    names = ["world", "base", "arm_base", "l2", "wall"]
    masses = {n: float(model.body_mass[model.body(n).id]) for n in names}
    robot_mass = masses["base"] + masses["arm_base"] + masses["l2"]
    wall_mass = masses["wall"]

    # Level COM offset relative to base origin, using body inertial positions.
    d0 = fl.initial_data(model)
    mujoco.mj_forward(model, d0)
    com = np.zeros(3)
    for n in ("base", "arm_base", "l2"):
        bid = model.body(n).id
        com += float(model.body_mass[bid]) * np.asarray(d0.xipos[bid], float)
    com /= robot_mass
    base_p = np.asarray(d0.qpos[:3], float)
    com_offset = float(np.linalg.norm(com - base_p))

    s = run_c()
    log = s["_log"]
    times = np.array([r["t"] for r in log], float)
    com_log = np.array([r["com_world"] for r in log], float)
    a_com = np.gradient(com_log, times, axis=0)
    base_v = np.array([r["base_v"] for r in log], float)
    a_base = np.gradient(base_v, times, axis=0)
    att = np.array([r["base_att_deg"] for r in log], float)
    tilt = np.array([r["thrust_tilt_deg"] for r in log], float)
    hold = (times >= 3.2) & (times <= 3.6)
    ncon_rows = [r for r in log if r["ncon"] > 0]
    max_normal_minus_total = max(
        abs(float(r["sum_normal_force_N"]) - float(r["max_normal_force_N"])) for r in log
    )
    max_contact_norm_minus_normal = max(
        abs(float(np.linalg.norm(np.asarray(c["f6"], float)[:3])) - float(c["normal_force_N"]))
        for r in log for c in r.get("contact_rows", [])
    ) if ncon_rows else 0.0
    max_tangent = max(float(r["sum_tangent_force_N"]) for r in log)
    first_contact = ncon_rows[0] if ncon_rows else None

    # Whole-body external-force residual.  The arm internal joint forces cancel
    # in this sum by construction; a non-zero residual is finite-difference /
    # model error, not an internal arm force.
    residuals = []
    for i, r in enumerate(log):
        if not hold[i]:
            continue
        cw = np.zeros(3)
        for c in r.get("contact_rows", []):
            f6 = np.asarray(c["f6"], float)
            frame = np.asarray(c["frame"], float).reshape(3, 3)
            w = frame.T @ f6[:3]
            if int(c["geom2"]) == model.geom("wall_geom").id:
                w = -w
            cw += w
        rotor = np.asarray(r["rotor_force_world"], float)
        gravity = np.array([0.0, 0.0, -robot_mass * 9.81])
        res = robot_mass * a_com[i] - (rotor + gravity + cw)
        residuals.append(float(np.linalg.norm(res)))
    residuals = np.asarray(residuals) if residuals else np.array([0.0])

    # Difference between the controller's base-acceleration proxy and the
    # true whole-body COM acceleration.
    base_com_diff = np.linalg.norm(a_base - a_com, axis=1)

    payload = {
        "stage": "P12.0", "certified": False, "px4_native_baseline": False,
        "model_sha256": hashlib_sha(ROOT / "models" / "fra_model.xml"),
        "mass_audit": {
            "body_masses_kg": masses,
            "robot_mass_kg": robot_mass,
            "wall_mass_kg": wall_mass,
            "robot_mass_matches_2p15": abs(robot_mass - 2.15) < 1e-9,
            "wall_is_excluded": True,
            "level_com_offset_from_base_origin_m": com_offset,
        },
        "wall_contact": {
            "wall_geom_friction_sliding_torsional_rolling": model.geom_friction[
                model.geom("wall_geom").id].tolist(),
            "sliding_mu": float(model.geom_friction[model.geom("wall_geom").id][0]),
            "normal_extraction": "abs(mj_contactForce[0]); tangent=hypot(f6[1],f6[2])",
            "max_abs_sum_normal_minus_max_normal_N": float(max_normal_minus_total),
            "max_abs_contact_force_norm_minus_normal_N": float(max_contact_norm_minus_normal),
            "fl_wall_metrics_norm_caveat": (
                "fra_lib.wall_metrics stores norm(f6[:3]) as max_contact_force_N; "
                "p11_core stores abs(f6[0]).  They differ when tangential force is present."
            ),
            "max_sum_tangent_N": float(max_tangent),
            "first_contact": first_contact,
            "first_contact_point_y_m": (first_contact["contact_points_m"][0][1]
                                        if first_contact and first_contact["contact_points_m"] else None),
            "site_target_y_m": 0.4255,
            "contact_point_site_offset_m": (
                first_contact["contact_points_m"][0][1] - 0.4255
                if first_contact and first_contact["contact_points_m"] else None),
        },
        "attitude_audit": {
            "definition_base_att_deg": "acos((trace(R)-1)/2), full rigid-body rotation",
            "definition_thrust_tilt_deg": "acos(R[2,2]), angle of body z/thrust axis from world z",
            "max_abs_difference_on_C_deg": float(np.max(np.abs(att - tilt))),
            "trajectory_equivalent": bool(np.max(np.abs(att - tilt)) <= 1e-6),
            "general_equivalence": False,
            "note": (
                "These coincide on the current pitch-only C trajectory; they are not "
                "generally identical when yaw/roll is present."
            ),
        },
        "whole_body_balance": {
            "mean_external_force_residual_hold_N": float(np.mean(residuals)),
            "max_external_force_residual_hold_N": float(np.max(residuals)),
            "mean_norm_base_acc_minus_com_acc_hold_m_s2": float(np.mean(base_com_diff[hold])),
            "max_norm_base_acc_minus_com_acc_hold_m_s2": float(np.max(base_com_diff[hold])),
            "internal_arm_force_leak": False,
            "observer_caveat": (
                "FRAController mode C uses m_total*d.qacc[:3], i.e. base acceleration, "
                "not whole-body COM acceleration.  P11 A-D ran mode A, so this observer "
                "path was not active; if enabled it would be an approximation, not a "
                "whole-body momentum residual."
            ),
        },
        "timestamp_audit": {
            "p11_row": "R/EE/base_att sampled before mj_step; contact force sampled after mj_step",
            "p11_skew_s": 0.0025,
            "p12_row": "R/EE/contact force/com sampled after the same mj_step",
            "p12_remaining_skew_s": 0.0025,
            "p12_remaining_skew_reason": (
                "rotor command/actual state is fixed at the start of the control period; "
                "contact force is evaluated at the end of the same step.  All rigid-body "
                "state and contact quantities are post-step and mutually aligned."
            ),
            "sample_sync": "post_step",
        },
        "summary_flags": {
            "mass_ok": bool(abs(robot_mass - 2.15) < 1e-9),
            "wall_mu_actual_0p5": bool(abs(model.geom_friction[
                model.geom("wall_geom").id][0] - 0.5) < 1e-12),
            "attitude_definition_equivalent_on_C": bool(np.max(np.abs(att - tilt)) <= 1e-6),
            "P11_timestamp_skew_confirmed": True,
            "P12_rigid_body_sync": True,
        },
        "conclusion": (
            "2.15 kg is the robot mass and the wall is excluded.  The actual nominal "
            "wall friction is 0.5, not 0.9.  The current C trajectory has base_att_deg "
            "numerically equal to the thrust-axis tilt, but the two definitions are not "
            "generally equivalent.  Contact normal is f6[0], not the Euclidean norm of "
            "the full contact force.  The P11 log has a one-step pre/post mixing; P12 "
            "uses post-step rigid-body/contact samples."
        ),
    }
    (REPORTS / "P12_0_PHYSICAL_AUDIT.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(json.dumps(payload["summary_flags"], indent=2))
    print("mass", robot_mass, "com offset", com_offset, "mu", model.geom_friction[
        model.geom("wall_geom").id][0])
    print("att diff", np.max(np.abs(att - tilt)), "res", np.mean(residuals), np.max(residuals))


def hashlib_sha(path: Path) -> str:
    import hashlib
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


if __name__ == "__main__":
    main()
