#!/usr/bin/env python3
"""Shared Stage 3 model / rotor-allocation helpers."""

import math
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent
MODEL_STAGE3 = ROOT / "model" / "underactuated_arm_stage3.xml"
MODEL_G0 = ROOT / "model" / "underactuated_arm_g0.xml"
MODEL_FREEBASE = ROOT / "model" / "underactuated_arm_freebase_joint.xml"
ROTOR_NAMES = ["rotor_1", "rotor_2", "rotor_3", "rotor_4"]
ROTOR_ACT_NAMES = ["rotor_act_1", "rotor_act_2", "rotor_act_3", "rotor_act_4"]
ROTOR_SIGNS = np.array([1.0, -1.0, 1.0, -1.0])
KAPPA_M = 0.02
CT_N_PER_RAD2 = 2.0e-5
OMEGA_MAX = math.sqrt(4.0 / CT_N_PER_RAD2)
MASS_TOTAL = 0.828
GRAVITY = 9.81


def load(path=MODEL_STAGE3):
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


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_error_vec(q, q_ref):
    """Vector part of q^{-1} * q_ref."""
    qc = np.array([q[0], -q[1], -q[2], -q[3]])
    e = quat_mul(qc, q_ref)
    return e[1:4]


def reset(model, data, z=1.0, arm_deg=-90.0, xy=(0.0, 0.0)):
    mujoco.mj_resetData(model, data)
    data.qpos[:] = 0.0
    data.qvel[:] = 0.0
    data.qpos[0:3] = [xy[0], xy[1], z]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7] = math.radians(arm_deg)
    data.ctrl[:] = 0.0
    data.xfrc_applied[:] = 0.0
    data.qfrc_applied[:] = 0.0
    mujoco.mj_forward(model, data)


def rotor_ids(model):
    return [model.actuator(n).id for n in ROTOR_ACT_NAMES]


def rotor_site_ids(model):
    return [model.site(n).id for n in ROTOR_NAMES]


def h_matrix(model, data):
    """6x4 physical rotor wrench matrix: [Fx,Fy,Fz,tx,ty,tz] = H f."""
    base_id = model.body("base").id
    base_pos = np.array(data.xpos[base_id])
    aids = rotor_ids(model)
    H = np.zeros((6, 4))
    for i, aid in enumerate(aids):
        sid = int(model.actuator_trnid[aid, 0])
        gear = np.array(model.actuator_gear[aid])
        R = np.array(data.site_xmat[sid]).reshape(3, 3)
        force = R @ gear[0:3]
        torque_local = R @ gear[3:6]
        r = np.array(data.site_xpos[sid]) - base_pos
        H[0:3, i] = force
        H[3:6, i] = torque_local + np.cross(r, force)
    return H


def hover_forces(model, data):
    H = h_matrix(model, data)
    H4 = H[[2, 3, 4, 5], :]
    W = MASS_TOTAL * GRAVITY
    base_id = model.body("base").id
    com = np.array(data.subtree_com[base_id]) - np.array(data.xpos[base_id])
    # Gravity acts at the subtree COM, not at the base origin.  The rotor
    # wrench must cancel it, hence the opposite torque sign.
    wrench = np.array([0.0, 0.0, W, com[1] * W, -com[0] * W, 0.0])
    f = np.linalg.solve(H4, wrench[[2, 3, 4, 5]])
    return f, H, H4


def apply_rotor_forces(model, data, forces):
    """Apply equivalent body wrench at base for comparison only."""
    base_id = model.body("base").id
    H = h_matrix(model, data)
    wrench = H @ np.asarray(forces, dtype=float)
    data.xfrc_applied[base_id, 0:6] = wrench
    return wrench
