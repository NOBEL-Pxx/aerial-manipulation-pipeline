#!/usr/bin/env python3
"""G0 model checks for the paper-inspired underactuated aerial manipulator.

Covers:
- mass / CoM / free fall (baseline)
- rotor allocation and hover thrust
- 1-DoF joint PD dynamics with fixed base
- wall contact normal force and friction direction

All numeric outputs are written to reports/G0_model_validation_v2.json.
The controller is deliberately NOT implemented here.
"""

import json
import math
from pathlib import Path

import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parent
MODEL_BASE = ROOT / "model" / "underactuated_arm.xml"
MODEL_G0 = ROOT / "model" / "underactuated_arm_g0.xml"
MODEL_JOINT = ROOT / "model" / "underactuated_arm_joint_test.xml"
OUT = ROOT / "reports" / "G0_model_validation_v2.json"


def load(path):
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def quat_to_rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def reset(model, data, z=1.0, arm_deg=0.0):
    mujoco.mj_resetData(model, data)
    data.qpos[:] = 0.0
    data.qvel[:] = 0.0
    data.qpos[0:3] = [0.0, 0.0, z]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7] = math.radians(arm_deg)
    data.xfrc_applied[:] = 0.0
    mujoco.mj_forward(model, data)


def baseline_checks():
    model, data = load(MODEL_BASE)
    base_id = model.body("base").id
    arm_id = model.body("arm").id

    mass_total = float(sum(model.body_mass))
    mass_base = float(model.body_mass[base_id])
    mass_arm = float(model.body_mass[arm_id])

    # MuJoCo subtree COM for the base subtree, expressed in base frame.
    com_world = np.array(data.subtree_com[base_id])
    base_pos = np.array(data.xpos[base_id])
    com_body = com_world - base_pos
    analytic_com = np.array([0.02 * (0.05 + 0.1025) / mass_total, 0.0, 0.0])
    com_error = float(np.linalg.norm(com_body - analytic_com))

    reset(model, data, z=1.0, arm_deg=0.0)
    for _ in range(100):
        mujoco.mj_step(model, data)
    z = float(data.qpos[2])
    vz = float(data.qvel[2])
    analytic_z = 1.0 - 0.5 * 9.81 * 0.1**2
    analytic_vz = -9.81 * 0.1

    return {
        "model": str(MODEL_BASE),
        "nbody": int(model.nbody),
        "njnt": int(model.njnt),
        "nq": int(model.nq),
        "nv": int(model.nv),
        "total_mass_kg": mass_total,
        "base_body_mass_kg": mass_base,
        "arm_body_mass_kg": mass_arm,
        "subtree_com_world": com_world.tolist(),
        "base_position_world": base_pos.tolist(),
        "subtree_com_body_frame": com_body.tolist(),
        "analytic_com_body_frame": analytic_com.tolist(),
        "com_error_m": com_error,
        "free_fall_z_after_0p1s": z,
        "free_fall_vz_after_0p1s": vz,
        "analytic_z_after_0p1s": analytic_z,
        "analytic_vz_after_0p1s": analytic_vz,
        "free_fall_z_error_m": z - analytic_z,
        "free_fall_vz_error_m_per_s": vz - analytic_vz,
        "all_finite": bool(np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))),
    }


def rotor_geometry(model, data):
    base_id = model.body("base").id
    site_names = ["rotor_1", "rotor_2", "rotor_3", "rotor_4"]
    sites = [model.site(n).id for n in site_names]
    base_pos = np.array(data.xpos[base_id])
    positions = [np.array(data.site_xpos[s]) - base_pos for s in sites]
    return base_id, sites, positions


def apply_rotor_forces(model, data, forces):
    base_id, sites, positions = rotor_geometry(model, data)
    force = np.zeros(3)
    torque = np.zeros(3)
    for f, r in zip(forces, positions):
        f = np.asarray(f, dtype=float)
        force += f
        torque += np.cross(r, f)
    data.xfrc_applied[base_id, 0:3] = force
    data.xfrc_applied[base_id, 3:6] = torque
    return force, torque


def rotor_h_matrix(model, data):
    """6x4 matrix mapping individual rotor vertical thrust to body wrench."""
    base_id, sites, positions = rotor_geometry(model, data)
    H = np.zeros((6, 4))
    for i, r in enumerate(positions):
        f = np.array([0.0, 0.0, 1.0])
        H[0:3, i] = f
        H[3:6, i] = np.cross(r, f)
    return H


def rotor_checks():
    model, data = load(MODEL_G0)
    reset(model, data, z=1.0, arm_deg=-90.0)
    base_id, sites, positions = rotor_geometry(model, data)
    mass = float(sum(model.body_mass))
    total_force = mass * 9.81
    com_body = np.array(data.subtree_com[base_id]) - np.array(data.xpos[base_id])
    # Trim the vertical thrust resultant to the total COM x so the hover
    # wrench has no residual pitch torque. This is a G0 trim, not a controller.
    diff = total_force * float(com_body[0]) / 0.35
    front_pair = (total_force + diff) / 2.0
    rear_pair = (total_force - diff) / 2.0
    hover = [
        [0.0, 0.0, front_pair / 2.0],
        [0.0, 0.0, rear_pair / 2.0],
        [0.0, 0.0, rear_pair / 2.0],
        [0.0, 0.0, front_pair / 2.0],
    ]
    hover_each = total_force / 4.0
    H = rotor_h_matrix(model, data)

    apply_rotor_forces(model, data, hover)
    mujoco.mj_forward(model, data)
    hover_qacc = np.array(data.qacc).copy()
    hover_wrench = np.array([*np.sum(np.array(hover), axis=0), *np.sum([np.cross(r, f) for r, f in zip(positions, hover)], axis=0)])

    # 0.1 s hover hold with arm vertical down (zero gravity torque).
    reset(model, data, z=1.0, arm_deg=-90.0)
    z0 = float(data.qpos[2])
    max_xy = 0.0
    max_ang = 0.0
    for _ in range(100):
        apply_rotor_forces(model, data, hover)
        mujoco.mj_step(model, data)
        max_xy = max(max_xy, float(np.linalg.norm(data.qpos[0:2])))
        max_ang = max(max_ang, float(np.linalg.norm(data.qvel[3:6])))
    hover_drift = {
        "z_start": z0,
        "z_end": float(data.qpos[2]),
        "z_drift_m": float(data.qpos[2] - z0),
        "max_horizontal_drift_m": max_xy,
        "max_angular_speed_rad_s": max_ang,
    }

    # Pure roll differential: +delta on rotors with y>0, -delta on y<0.
    reset(model, data, z=1.0, arm_deg=-90.0)
    delta = 0.1
    roll_forces = [[0, 0, delta], [0, 0, delta], [0, 0, -delta], [0, 0, -delta]]
    roll_wrench = apply_rotor_forces(model, data, roll_forces)
    mujoco.mj_forward(model, data)
    roll_qacc = np.array(data.qacc).copy()

    # Pure pitch differential: +delta on x>0, -delta on x<0.
    reset(model, data, z=1.0, arm_deg=-90.0)
    pitch_forces = [[0, 0, delta], [0, 0, -delta], [0, 0, -delta], [0, 0, delta]]
    pitch_wrench = apply_rotor_forces(model, data, pitch_forces)
    mujoco.mj_forward(model, data)
    pitch_qacc = np.array(data.qacc).copy()

    return {
        "mass_total_kg": mass,
        "hover_com_x_m": float(com_body[0]),
        "hover_trim_diff_n": diff,
        "hover_front_rotor_n": front_pair / 2.0,
        "hover_rear_rotor_n": rear_pair / 2.0,
        "hover_force_per_rotor_n": hover_each,
        "hover_total_force_n": 4.0 * hover_each,
        "hover_weight_n": mass * 9.81,
        "hover_wrench": hover_wrench.tolist(),
        "hover_qacc": hover_qacc.tolist(),
        "hover_qacc_linear_norm": float(np.linalg.norm(hover_qacc[0:3])),
        "hover_qacc_angular_norm": float(np.linalg.norm(hover_qacc[3:6])),
        "hover_0p1s": hover_drift,
        "rotor_positions_body": [p.tolist() for p in positions],
        "H_6x4": H.tolist(),
        "roll_delta_n": delta,
        "roll_wrench": np.asarray(roll_wrench).tolist(),
        "roll_qacc": roll_qacc.tolist(),
        "pitch_wrench": np.asarray(pitch_wrench).tolist(),
        "pitch_qacc": pitch_qacc.tolist(),
        "roll_qacc_x": float(roll_qacc[3]),
        "pitch_qacc_y": float(pitch_qacc[4]),
    }


def joint_checks():
    model, data = load(MODEL_JOINT)
    arm_id = model.body("arm").id
    kp = 400.0
    kd = 30.0
    cmd = 0.02
    dt = model.opt.timestep
    n = int(1.0 / dt)

    # Inertia about the hinge, including the parallel-axis term.
    ipos = np.array(model.body_ipos[arm_id])
    inertia_com = np.array(model.body_inertia[arm_id])
    I_joint = float(inertia_com[1] + model.body_mass[arm_id] * (ipos[0] ** 2 + ipos[2] ** 2))

    reset(model, data, z=1.0, arm_deg=0.0)
    # Weld keeps base fixed; gravity is zero in this test model.
    log_t, log_eta, log_eta_dot, log_tau = [], [], [], []
    for k in range(n):
        eta = float(data.qpos[7])
        eta_dot = float(data.qvel[6])
        acc = kp * (cmd - eta) - kd * eta_dot
        tau = I_joint * acc
        data.ctrl[0] = tau
        mujoco.mj_step(model, data)
        log_t.append(k * dt)
        log_eta.append(float(data.qpos[7]))
        log_eta_dot.append(float(data.qvel[6]))
        log_tau.append(tau)

    # Analytic integration of the same acceleration-level ODE.
    t = np.array(log_t)
    eta = np.zeros_like(t)
    eta_dot = np.zeros_like(t)
    eta[0] = 0.0
    eta_dot[0] = 0.0
    for k in range(1, len(t)):
        a = kp * (cmd - eta[k - 1]) - kd * eta_dot[k - 1]
        eta_dot[k] = eta_dot[k - 1] + a * dt
        eta[k] = eta[k - 1] + eta_dot[k] * dt
    err = np.array(log_eta) - eta
    max_abs_err = float(np.max(np.abs(err)))
    rms_err = float(np.sqrt(np.mean(err**2)))

    return {
        "model": str(MODEL_JOINT),
        "neq": int(model.neq),
        "gravity": np.array(model.opt.gravity).tolist(),
        "kp_arm": kp,
        "kd_arm": kd,
        "joint_inertia_kg_m2": I_joint,
        "cmd_rad": cmd,
        "target_rad": cmd,
        "time_s": t.tolist(),
        "eta_rad": [float(x) for x in log_eta],
        "final_eta_rad": float(data.qpos[7]),
        "final_eta_dot_rad_s": float(data.qvel[6]),
        "overshoot_rad": float(np.max(log_eta) - cmd),
        "max_abs_error_vs_analytic_rad": max_abs_err,
        "rms_error_vs_analytic_rad": rms_err,
        "max_tau_nm": float(np.max(np.abs(log_tau))),
        "base_qacc_norm": float(np.linalg.norm(data.qacc[0:6])),
        "samples": len(t),
    }


def contact_checks():
    model, data = load(MODEL_G0)
    wall_id = model.geom("wall").id
    tool_geom_id = model.geom("ee_tool").id
    offsets = [0.036, 0.039, 0.042, 0.046, 0.050, 0.055]
    results = []

    for off in offsets:
        reset(model, data, z=1.0, arm_deg=0.0)
        data.qpos[0] = off
        mujoco.mj_forward(model, data)
        con = []
        for i in range(data.ncon):
            c = data.contact[i]
            if {int(c.geom1), int(c.geom2)} == {wall_id, tool_geom_id}:
                force = np.zeros(6)
                mujoco.mj_contactForce(model, data, i, force)
                frame = np.array(c.frame).reshape(3, 3)
                normal_world = frame[0, :]
                tangent1_world = frame[1, :]
                tangent2_world = frame[2, :]
                contact_world = np.array(c.pos)
                normal_force_world = normal_world * force[0]
                friction_world = tangent1_world * force[1] + tangent2_world * force[2]
                con.append({
                    "index": i,
                    "dist": float(c.dist),
                    "force_normal": float(force[0]),
                    "force_tangent1": float(force[1]),
                    "force_tangent2": float(force[2]),
                    "normal_world": normal_world.tolist(),
                    "friction_world": friction_world.tolist(),
                    "contact_world": contact_world.tolist(),
                    "normal_force_world": normal_force_world.tolist(),
                    "friction_norm": float(np.linalg.norm(friction_world)),
                })
        ee_center_x = 0.255 + off
        nominal_pen = max(0.0, ee_center_x + 0.01 - 0.30)
        results.append({
            "base_x_offset_m": off,
            "ee_center_x_m": ee_center_x,
            "nominal_penetration_m": nominal_pen,
            "ncon": int(data.ncon),
            "contacts": con,
            "base_qacc_x": float(data.qacc[0]),
            "base_qacc_norm": float(np.linalg.norm(data.qacc[0:3])),
        })

    # Friction direction: push base +y while in contact.
    reset(model, data, z=1.0, arm_deg=0.0)
    data.qpos[0] = 0.055
    data.qvel[1] = 0.1
    mujoco.mj_forward(model, data)
    friction = []
    for i in range(data.ncon):
        c = data.contact[i]
        if {int(c.geom1), int(c.geom2)} == {wall_id, tool_geom_id}:
            force = np.zeros(6)
            mujoco.mj_contactForce(model, data, i, force)
            frame = np.array(c.frame).reshape(3, 3)
            fw = frame[1, :] * force[1] + frame[2, :] * force[2]
            friction.append({
                "force_tangent1": float(force[1]),
                "force_tangent2": float(force[2]),
                "friction_world": fw.tolist(),
                "friction_y": float(fw[1]),
            })

    return {
        "wall": str(MODEL_G0),
        "wall_plane_x_m": 0.30,
        "wall_normal": [-1.0, 0.0, 0.0],
        "arm_geom_radius_m": 0.01,
        "offsets": results,
        "penetration_m": [r["nominal_penetration_m"] for r in results],
        "normal_force_n": [r["contacts"][0]["force_normal"] for r in results],
        "ncon_at_1mm": results[0]["ncon"],
        "friction_test_base_qvel_y": 0.1,
        "friction_test": friction,
        "friction_world": friction[0]["friction_world"] if friction else [0.0, 0.0, 0.0],
    }


def main():
    report = {
        "classification": "G0_MODEL_CHECKS_V2",
        "note": "Rotor forces are applied as equivalent body wrenches; no rotor actuator or H matrix from the paper. Joint test fixes the base with a weld and zero gravity to isolate Eq. (6). Contact test uses MuJoCo soft contact, not the paper's contact stiffness.",
        "baseline": baseline_checks(),
        "rotor": rotor_checks(),
        "joint": joint_checks(),
        "contact": contact_checks(),
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({
        "out": str(OUT),
        "mass": report["baseline"]["total_mass_kg"],
        "com_error_m": report["baseline"]["com_error_m"],
        "free_fall_vz_error": report["baseline"]["free_fall_vz_error_m_per_s"],
        "hover_qacc_linear": report["rotor"]["hover_qacc_linear_norm"],
        "hover_qacc_angular": report["rotor"]["hover_qacc_angular_norm"],
        "hover_drift_m": report["rotor"]["hover_0p1s"]["z_drift_m"],
        "roll_qacc_x": report["rotor"]["roll_qacc_x"],
        "pitch_qacc_y": report["rotor"]["pitch_qacc_y"],
        "joint_final_eta": report["joint"]["final_eta_rad"],
        "joint_max_err": report["joint"]["max_abs_error_vs_analytic_rad"],
        "contact_ncon": [r["ncon"] for r in report["contact"]["offsets"]],
        "contact_forces": [[c["force_normal"] for c in r["contacts"]] for r in report["contact"]["offsets"]],
        "friction": report["contact"]["friction_test"],
    }, indent=2))


if __name__ == "__main__":
    main()
