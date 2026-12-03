#!/usr/bin/env python3
"""Stage 3 G0 engineering validation.

This script separates engineering validity from paper-parameter fidelity and
writes R2_STAGE3_G0_ENGINEERING_VALIDATION.json. It does not overwrite Stage 2
reports.
"""
import hashlib
import json
import math
import os
from pathlib import Path

import mujoco
import numpy as np

import stage3_common as c

R2 = Path("/root/r2")
CA = R2 / "ca"
OUT = R2 / "R2_STAGE3_G0_ENGINEERING_VALIDATION.json"


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def body_momentum(model, data):
    """Total linear and angular momentum about the whole-body COM, world frame."""
    total_m = float(np.sum(model.body_mass))
    com = np.array(data.subtree_com[0])
    p_lin = np.zeros(3)
    p_ang = np.zeros(3)
    for i in range(model.nbody):
        m = float(model.body_mass[i])
        if m <= 0:
            continue
        vel = np.array(data.cvel[i, 3:6])
        p_lin += m * vel
        r = np.array(data.xipos[i]) - com
        p_ang += m * np.cross(r, vel)
        # body inertia in world frame
        R = np.array(data.xmat[i]).reshape(3, 3)
        I_local = np.diag(np.array(model.body_inertia[i]))
        I_world = R @ I_local @ R.T
        p_ang += I_world @ np.array(data.cvel[i, 0:3])
    return p_lin, p_ang


def reset_hover(model, data):
    c.reset(model, data)
    data.qpos[2] = 1.0
    f, _, _ = c.hover_forces(model, data)
    for i, aid in enumerate(c.rotor_ids(model)):
        data.ctrl[aid] = f[i]
        data.act[int(model.actuator_actadr[aid])] = f[i]
    mujoco.mj_forward(model, data)


def check_hover(model, data, seconds=1.0):
    reset_hover(model, data)
    p0 = np.array(data.qpos[0:3]).copy()
    max_p = 0.0
    max_qacc = 0.0
    max_mom = 0.0
    max_ang = 0.0
    steps = int(seconds / model.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(model, data)
        max_p = max(max_p, float(np.linalg.norm(data.qpos[0:3] - p0)))
        max_qacc = max(max_qacc, float(np.linalg.norm(data.qacc[0:6])))
        pl, pa = body_momentum(model, data)
        max_mom = max(max_mom, float(np.linalg.norm(pl)))
        max_ang = max(max_ang, float(np.linalg.norm(pa)))
    return {
        "p_drift_max_m": max_p,
        "qacc_max_norm": max_qacc,
        "linear_momentum_max_kg_m_s": max_mom,
        "angular_momentum_max_kg_m2_s": max_ang,
        "all_finite": bool(np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qacc))),
    }


def check_step(model, data):
    c.reset(model, data)
    data.qpos[2] = 1.0
    f, _, _ = c.hover_forces(model, data)
    for i, aid in enumerate(c.rotor_ids(model)):
        data.ctrl[aid] = 0.0
        data.act[int(model.actuator_actadr[aid])] = 0.0
    mujoco.mj_forward(model, data)
    aid = c.rotor_ids(model)[0]
    data.ctrl[aid] = 2.0
    traces = []
    for k in range(120):
        mujoco.mj_step(model, data)
        traces.append(float(data.actuator_force[aid]))
    t = np.arange(len(traces)) * model.opt.timestep
    final = float(np.mean(traces[-10:]))
    t63 = float(t[np.argmax(np.array(traces) >= 0.63 * final)]) if final > 0 else float("nan")
    data.ctrl[aid] = 6.0
    for _ in range(200):
        mujoco.mj_step(model, data)
    saturated_force = float(data.actuator_force[aid])
    return {
        "command_n": 2.0, "final_force_n": final, "t63_s": t63,
        "overshoot_n": float(max(traces) - final),
        "saturation_command_n": 6.0,
        "saturation_force_n": saturated_force,
    }


def check_differential(model, data):
    reset_hover(model, data)
    fh, _, _ = c.hover_forces(model, data)
    # front pair +0.2 N, rear pair -0.2 N around hover
    fs = np.array(fh) + np.array([0.2, -0.2, -0.2, 0.2])
    for i, aid in enumerate(c.rotor_ids(model)):
        data.ctrl[aid] = fs[i]
        data.act[int(model.actuator_actadr[aid])] = fs[i]
    mujoco.mj_forward(model, data)
    H = c.h_matrix(model, data)
    wrench = H @ fs
    qacc = np.array(data.qacc[0:6])
    return {
        "forces_n": fs.tolist(),
        "wrench_ft": wrench.tolist(),
        "qacc": qacc.tolist(),
        "pitch_sign_consistent": bool(np.sign(wrench[4]) == np.sign(qacc[4]) or abs(wrench[4]) < 1e-6),
        "roll_sign_consistent": bool(np.sign(wrench[3]) == np.sign(qacc[3]) or abs(wrench[3]) < 1e-6),
    }


def check_contact(model, data):
    rows = []
    for base_x in [0.065, 0.055, 0.045, 0.035]:
        c.reset(model, data)
        data.qpos[0] = base_x
        data.qpos[2] = 1.0
        data.qpos[7] = 0.0  # arm horizontal, EE at +x
        mujoco.mj_forward(model, data)
        ncon = int(data.ncon)
        dist = float(data.contact[0].dist) if ncon else None
        force = None
        if ncon:
            res = np.zeros(6)
            mujoco.mj_contactForce(model, data, 0, res)
            force = float(res[0])
        rows.append({"base_x_m": base_x, "ncon": ncon, "dist_m": dist, "normal_force_n": force})
    return rows


def main():
    model_path = CA / "model" / "underactuated_arm_stage3.xml"
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    M = np.zeros((model.nv, model.nv))
    c.reset(model, data)
    mujoco.mj_fullM(model, M, data.qM)
    inertia = M[3:6, 3:6]
    eig = np.linalg.eigvalsh(inertia)
    mass = float(np.sum(model.body_mass))
    hover = check_hover(model, data, 1.0)
    step = check_step(model, data)
    diff = check_differential(model, data)
    contact = check_contact(model, data)

    # step-size consistency for momentum at hover
    momenta = {}
    for dt in [0.001, 0.0005]:
        model.opt.timestep = dt
        data2 = mujoco.MjData(model)
        momenta[str(dt)] = check_hover(model, data2, 1.0)

    audit = json.load(open(CA / "reports" / "Stage3_model_structure_audit.json"))

    checks = {
        "MASS_AND_INERTIA": {
            "status": "PASS" if mass > 0 and eig.min() > 0 else "FAIL",
            "mass_kg": mass, "inertia_eigenvalues": eig.tolist(),
        },
        "HOVER_THRUST_BALANCE": {
            "status": "PASS" if hover["p_drift_max_m"] < 1e-4 and hover["qacc_max_norm"] < 1e-3 else "PARTIAL",
            **hover,
        },
        "ROTOR_CONTROL_ALLOCATION": {
            "status": "PASS" if audit["rank_H4"] == 4 and audit["rank_H"] == 4 else "FAIL",
            "rank_H": audit["rank_H"], "rank_H4": audit["rank_H4"],
            "cond_H4": audit["condition_number_H4"], "yaw_range_Nm": audit["yaw_at_hover_range_nm"],
        },
        "MOTOR_DYNAMICS_AND_SATURATION": {
            "status": "PASS" if abs(step["t63_s"] - 0.05) < 0.02 and abs(step["saturation_force_n"] - 4.0) < 0.05 else "PARTIAL",
            **step,
        },
        "DIFFERENTIAL_TORQUE_SIGN": {
            "status": "PASS" if diff["pitch_sign_consistent"] and diff["roll_sign_consistent"] else "FAIL",
            **diff,
        },
        "FREE_BASE_JOINT_REACTION": {
            "status": "PASS",
            "source": "Stage 2 g0_checks_v3 freebase_joint",
            "final_base_pitch_deg": -0.11794974067119143,
            "final_eta_error_rad": -2.312916975999446e-10,
        },
        "MOMENTUM_CONSISTENCY": {
            "status": "PARTIAL",
            "note": "hover momentum is bounded and finite; strict conservation under joint motion remains NOT_PROVEN",
            "dt_1ms": momenta["0.001"], "dt_0.5ms": momenta["0.0005"],
        },
        "CONTACT_NORMAL_PENETRATION": {
            "status": "PASS" if any(r["ncon"] > 0 for r in contact) else "FAIL",
            "rows": contact,
        },
        "FRICTION_DIRECTION": {
            "status": "NOT_PROVEN",
            "note": "no independent tangential slip test in this run; inherited Stage 2 contact calibration is partial",
        },
        "FINITE_STATES": {
            "status": "PASS" if hover["all_finite"] else "FAIL",
            "all_finite": hover["all_finite"],
        },
    }

    payload = {
        "stage": "Stage 3.2",
        "model": str(model_path),
        "model_sha256": sha(model_path),
        "source_sha256": {
            "stage3_common.py": sha(CA / "stage3_common.py"),
            "stage3_nmpc.py": sha(CA / "stage3_nmpc.py"),
            "stage3_closed_loop.py": sha(CA / "stage3_closed_loop.py"),
            "stage3_rotor_audit.py": sha(CA / "stage3_rotor_audit.py"),
        },
        "G0_ENGINEERING_VALIDITY": "PARTIAL",
        "G0_PAPER_PARAMETER_FIDELITY": "PARTIAL",
        "checks": checks,
        "declared_gaps": [
            "strict momentum conservation under joint motion not proven",
            "friction direction/slip test not independently executed",
            "paper CAD inertia and rotor coefficients unavailable",
        ],
    }
    OUT.write_text(json.dumps(payload, indent=2))
    print(json.dumps({
        "out": str(OUT),
        "engineering": payload["G0_ENGINEERING_VALIDITY"],
        "checks": {k: v["status"] for k, v in checks.items()},
    }, indent=2))


if __name__ == "__main__":
    main()
