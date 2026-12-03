"""P11.2: independent rotor-wrench mechanics audit.

Path A reproduces the existing controller's aggregate `xfrc_applied` at the base
body origin. Path B applies each rotor force at its actual rotor point through
`mujoco.mj_applyFT` and accumulates the resulting generalized force.  Path B does
not consume the controller's `A_MIX` output; the only shared quantities are the
model, rotor geometry, thrust vector and rotor drag coefficient.

The comparison is forward dynamics: both paths are evaluated from the same
qpos/qvel and the resulting qacc is compared.  The test is repeated for single
rotors, all-rotor patterns, several arm poses and a tilted base attitude.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

import fra_lib as fl

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"
BASE_ID = None
ROBOT_BODIES = ("base", "arm_base", "l2")


def _ids(m: mujoco.MjModel) -> dict:
    return {name: m.body(name).id for name in ROBOT_BODIES}


def _set_state(m: mujoco.MjModel, d: mujoco.MjData, pose: str) -> None:
    d.qpos[:] = 0.0
    d.qvel[:] = 0.0
    d.qpos[1] = -0.15
    d.qpos[2] = 1.60
    # Free joint quaternion: w,x,y,z.
    if pose == "level":
        d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        d.qpos[7:10] = [0.0, 0.0, 0.0]
    elif pose == "arm_pose_1":
        d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        d.qpos[7:10] = [0.5, -0.7, 0.35]
    elif pose == "arm_pose_2":
        d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        d.qpos[7:10] = [-0.8, 0.55, -0.45]
    elif pose == "tilted":
        q = Rotation.from_euler("xyz", [0.12, -0.08, 0.18]).as_quat()
        d.qpos[3:7] = [q[3], q[0], q[1], q[2]]
        d.qpos[7:10] = [0.25, -0.30, 0.15]
    else:
        raise ValueError(pose)
    mujoco.mj_forward(m, d)


def _body_axis(m: mujoco.MjModel, d: mujoco.MjData) -> np.ndarray:
    return np.asarray(d.xmat[m.body("base").id], float).reshape(3, 3)


def _rotor_forces(thrust: np.ndarray, R: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Path-A aggregate body force and body moment from rotor geometry."""
    f = np.zeros(3)
    m = np.zeros(3)
    for i in range(4):
        fi = np.array([0.0, 0.0, float(thrust[i])])
        f += fi
        m += np.cross(fl.ROTOR_POS[i], fi)
        m[2] += fl.DRAG_K * fl.ROTOR_SPIN[i] * float(thrust[i])
    return R @ f, R @ m


def evaluate(m: mujoco.MjModel, d: mujoco.MjData, thrust: np.ndarray) -> dict:
    """Evaluate path A and path B from the same state; return qacc and qfrc."""
    thrust = np.asarray(thrust, float)
    R = _body_axis(m, d)
    p = np.asarray(d.qpos[:3], float)
    base_id = m.body("base").id
    f_world, m_world = _rotor_forces(thrust, R)
    qfrc_a = np.zeros(m.nv)

    # Path A: the aggregate Cartesian wrench at the base body origin.
    d.xfrc_applied[:] = 0.0
    d.qfrc_applied[:] = 0.0
    d.xfrc_applied[base_id, :3] = f_world
    d.xfrc_applied[base_id, 3:] = m_world
    mujoco.mj_forward(m, d)
    qacc_a = np.asarray(d.qacc, float).copy()

    # The same aggregate wrench as a generalized force, for a direct qfrc check.
    mujoco.mj_applyFT(m, d, f_world, m_world, p, base_id, qfrc_a)

    # Path B: each actual rotor force at its actual point, then drag torque.
    d.xfrc_applied[:] = 0.0
    d.qfrc_applied[:] = 0.0
    qfrc_b = np.zeros(m.nv)
    for i in range(4):
        fi_body = np.array([0.0, 0.0, float(thrust[i])])
        f_i = R @ fi_body
        p_i = p + R @ fl.ROTOR_POS[i]
        qtmp = np.zeros(m.nv)
        mujoco.mj_applyFT(m, d, f_i, np.zeros(3), p_i, base_id, qtmp)
        qfrc_b += qtmp
        tau_drag_world = R @ np.array(
            [0.0, 0.0, fl.DRAG_K * fl.ROTOR_SPIN[i] * float(thrust[i])])
        qtmp[:] = 0.0
        mujoco.mj_applyFT(m, d, np.zeros(3), tau_drag_world, p_i, base_id, qtmp)
        qfrc_b += qtmp
    d.qfrc_applied[:] = qfrc_b
    mujoco.mj_forward(m, d)
    qacc_b = np.asarray(d.qacc, float).copy()

    # Direct per-rotor moments for the independent geometry check.
    direct_m_body = np.zeros(3)
    per_rotor_points = []
    for i in range(4):
        fi = np.array([0.0, 0.0, float(thrust[i])])
        direct_m_body += np.cross(fl.ROTOR_POS[i], fi)
        direct_m_body[2] += fl.DRAG_K * fl.ROTOR_SPIN[i] * float(thrust[i])
        per_rotor_points.append((p + R @ fl.ROTOR_POS[i]).tolist())
    direct_m_world = R @ direct_m_body
    qfrc_diff = qfrc_a - qfrc_b
    qacc_diff = qacc_a - qacc_b
    return {
        "thrust_N": thrust.tolist(),
        "f_world_N": f_world.tolist(),
        "m_world_Nm": m_world.tolist(),
        "direct_m_world_Nm": direct_m_world.tolist(),
        "direct_moment_abs_err_Nm": float(np.max(np.abs(m_world - direct_m_world))),
        "qfrc_a_from_aggregate": qfrc_a.tolist(),
        "qfrc_b_from_rotor_points": qfrc_b.tolist(),
        "qfrc_max_abs_diff": float(np.max(np.abs(qfrc_diff))),
        "qacc_a": qacc_a.tolist(),
        "qacc_b": qacc_b.tolist(),
        "qacc_max_abs_diff": float(np.max(np.abs(qacc_diff))),
        "qacc_relative_l2_diff": float(
            np.linalg.norm(qacc_diff) / max(1e-15, np.linalg.norm(qacc_b))),
        "base_linear_acc_a_m_s2": qacc_a[:3].tolist(),
        "base_linear_acc_b_m_s2": qacc_b[:3].tolist(),
        "base_angular_acc_a_rad_s2": qacc_a[3:6].tolist(),
        "base_angular_acc_b_rad_s2": qacc_b[3:6].tolist(),
        "joint_acc_a_rad_s2": qacc_a[6:9].tolist(),
        "joint_acc_b_rad_s2": qacc_b[6:9].tolist(),
        "rotor_points_world": per_rotor_points,
        "base_origin_world_m": p.tolist(),
        "R_world_from_body": R.tolist(),
    }


def _geometry(m: mujoco.MjModel, d: mujoco.MjData) -> dict:
    ids = _ids(m)
    masses = {name: float(m.body_mass[ids[name]]) for name in ROBOT_BODIES}
    total = sum(masses.values())
    # Body inertial origins (MuJoCo body ipos) and current world COM positions.
    ipos = {name: np.asarray(m.body(name).ipos, float).tolist() for name in ROBOT_BODIES}
    xipos = {name: np.asarray(d.xipos[ids[name]], float).tolist() for name in ROBOT_BODIES}
    com = sum(masses[name] * np.asarray(xipos[name], float) for name in ROBOT_BODIES) / total
    base_origin = np.asarray(d.qpos[:3], float)
    com_offset = com - base_origin
    # Rotor positions in body and world, relative to base and system COM.
    R = _body_axis(m, d)
    rotors = []
    for i, r in enumerate(fl.ROTOR_POS):
        rw = base_origin + R @ np.asarray(r, float)
        rotors.append({
            "i": i,
            "pos_body_m": r.tolist(),
            "pos_world_m": rw.tolist(),
            "lever_about_base_m": r.tolist(),
            "lever_about_system_com_m": (rw - com).tolist(),
            "spin_sign": float(fl.ROTOR_SPIN[i]),
        })
    # Compare the controller mixer's row geometry with direct cross products.
    direct_matrix = np.zeros((4, 4))
    direct_matrix[0] = np.ones(4)
    for i in range(4):
        r = fl.ROTOR_POS[i]
        direct_matrix[1, i] = r[1]
        direct_matrix[2, i] = -r[0]
        direct_matrix[3, i] = fl.DRAG_K * fl.ROTOR_SPIN[i]
    return {
        "body_masses_kg": masses,
        "robot_mass_kg": total,
        "base_body_ipos_m": ipos["base"],
        "body_ipos_m": ipos,
        "body_world_com_m": xipos,
        "system_com_world_m": com.tolist(),
        "system_com_minus_base_origin_m": com_offset.tolist(),
        "system_com_offset_norm_m": float(np.linalg.norm(com_offset)),
        "rotors": rotors,
        "A_MIX": np.asarray(fl.A_MIX, float).tolist(),
        "direct_geometry_matrix": direct_matrix.tolist(),
        "mixer_geometry_abs_err": float(np.max(np.abs(np.asarray(fl.A_MIX, float) - direct_matrix))),
    }


def main() -> None:
    m = fl.load_model()
    d = fl.initial_data(m)
    _set_state(m, d, "level")
    geometry = _geometry(m, d)
    base_id = m.body("base").id

    tests = []
    # Single-rotor tests, each from the same level state.
    for i in range(4):
        thrust = np.zeros(4)
        thrust[i] = 5.0
        _set_state(m, d, "level")
        r = evaluate(m, d, thrust)
        r.update({"test": "single_rotor", "rotor": i, "pose": "level"})
        tests.append(r)

    # All-rotor patterns, level and moved-arm states.
    patterns = {
        "all_5N": [5.0, 5.0, 5.0, 5.0],
        "ramp_5_6_7_8": [5.0, 6.0, 7.0, 8.0],
        "differential_10_0_10_0": [10.0, 0.0, 10.0, 0.0],
        "large_12_8_4_0": [12.0, 8.0, 4.0, 0.0],
        "biased_20_0_0_0": [20.0, 0.0, 0.0, 0.0],
    }
    for pose in ("level", "arm_pose_1", "arm_pose_2", "tilted"):
        for name, vals in patterns.items():
            _set_state(m, d, pose)
            r = evaluate(m, d, np.asarray(vals, float))
            r.update({"test": name, "pose": pose})
            tests.append(r)

    # A small pose x pattern sweep, with arm state deliberately non-zero.
    for pose in ("arm_pose_1", "arm_pose_2", "tilted"):
        for i in range(4):
            thrust = np.zeros(4)
            thrust[i] = 7.0
            _set_state(m, d, pose)
            r = evaluate(m, d, thrust)
            r.update({"test": f"single_rotor_{i}", "rotor": i, "pose": pose})
            tests.append(r)

    max_qacc = max(t["qacc_max_abs_diff"] for t in tests)
    max_qfrc = max(t["qfrc_max_abs_diff"] for t in tests)
    max_moment = max(t["direct_moment_abs_err_Nm"] for t in tests)
    # A deterministic pass threshold appropriate to double precision and implicitfast.
    pass_ok = bool(max_qacc < 1e-10 and max_qfrc < 1e-9 and max_moment < 1e-12)
    payload = {
        "stage": "P11.2",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "purpose": "Independent rigid-body rotor-wrench verification, not an internal A_MIX consistency check.",
        "paths": {
            "A": "aggregate xfrc_applied at base body origin; equivalent to the existing controller's wrench injection",
            "B": "per-rotor mj_applyFT at actual rotor points + per-rotor drag torque; generalized force accumulated into qfrc_applied",
        },
        "model": {
            "nq": int(m.nq), "nv": int(m.nv), "nbody": int(m.nbody),
            "base_body_id": int(base_id),
            "rotor_positions_body": np.asarray(fl.ROTOR_POS, float).tolist(),
            "rotor_spin": np.asarray(fl.ROTOR_SPIN, float).tolist(),
            "drag_k": float(fl.DRAG_K),
        },
        "geometry": geometry,
        "tests": tests,
        "summary": {
            "n_tests": len(tests),
            "max_qacc_abs_diff": float(max_qacc),
            "max_qfrc_abs_diff": float(max_qfrc),
            "max_direct_moment_abs_err_Nm": float(max_moment),
            "mixer_geometry_abs_err": float(geometry["mixer_geometry_abs_err"]),
            "pass_threshold_qacc": 1e-10,
            "pass_threshold_qfrc": 1e-9,
            "pass_threshold_direct_moment": 1e-12,
            "independent_mechanics_pass": pass_ok,
        },
        "interpretation": (
            "Path B uses actual rotor points and MuJoCo's Jacobian, not the controller's A_MIX output. "
            "A numerical agreement means the aggregate xfrc wrench is the same rigid-body wrench as four "
            "point forces plus rotor drag. It does not by itself prove the rotor-thrust state dynamics, "
            "motor lag, or contact model."
        ),
        "notes": [
            "The wall body has a geom mass and is excluded from the robot mass/COM.",
            "The base body inertial origin is at [0,0,0]; the full robot COM moves with the arm pose and is not at the base origin.",
            "Path A is evaluated with xfrc_applied at the base body origin; path B is evaluated with qfrc_applied from mj_applyFT.",
        ],
    }
    (OUT / "P11_2_ROTOR_MECHANICS.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({
        "pass": pass_ok,
        "n_tests": len(tests),
        "max_qacc": max_qacc,
        "max_qfrc": max_qfrc,
        "max_moment": max_moment,
        "mass": geometry["robot_mass_kg"],
        "com_offset_norm": geometry["system_com_offset_norm_m"],
        "mixer_err": geometry["mixer_geometry_abs_err"],
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
