"""Probe a full-MuJoCo virtual-contact static equilibrium solve."""
from __future__ import annotations
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
import numpy as np
import mujoco
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import fra_lib as fl

M_TOTAL = 2.15
G = 9.81
BASE_TARGET = np.array([0.0, 0.0055, 1.60])
SITE_TARGET = np.array([0.0, 0.4255, 1.52])
CP = np.array([0.0, 0.450, 1.52])
MU = 0.50
THRUST_MAX = 20.0
TAU_MAX = 5.0
ATT_MAX = 15.0

def q_from_rv(rv):
    q = Rotation.from_rotvec(np.asarray(rv, float)).as_quat()  # x,y,z,w
    return np.array([q[3], q[0], q[1], q[2]])

def residual(x, fn):
    p = x[0:3]
    rv = x[3:6]
    q = x[6:9]
    thrust = x[9:13]
    tau = x[13:16]
    ft = x[16]
    model = fl.load_model_contact("nominal")
    # disable actual contacts; this is a virtual contact-force equilibrium solve
    model.geom_contype[:] = 0
    model.geom_conaffinity[:] = 0
    d = mujoco.MjData(model)
    d.qpos[:3] = p
    d.qpos[3:7] = q_from_rv(rv)
    d.qpos[7:10] = q
    d.qvel[:] = 0.0
    d.qacc[:] = 0.0
    d.qfrc_applied[:] = 0.0
    mujoco.mj_forward(model, d)
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, d.qpos[3:7])
    R = R.reshape(3, 3)
    qfrc = np.zeros(model.nv)
    # rotors at actual points
    for i in range(4):
        force_w = R @ np.array([0.0, 0.0, thrust[i]])
        torque_w = R @ np.array([0.0, 0.0, fl.DRAG_K * fl.ROTOR_SPIN[i] * thrust[i]])
        point = p + R @ fl.ROTOR_POS[i]
        mujoco.mj_applyFT(model, d, force_w, torque_w, point, model.body("base").id, qfrc)
    qfrc[6:9] += tau
    # virtual wall contact at the l2 capsule tip's wall-side point
    contact_force = np.array([0.0, -fn, ft])
    mujoco.mj_applyFT(model, d, contact_force, np.zeros(3), CP, model.body("l2").id, qfrc)
    # equilibrium residual in generalized coordinates
    eq = qfrc - np.asarray(d.qfrc_bias, float)
    fk = fl.arm_fk(p, R, q)
    geom = fk["ee"] - SITE_TARGET
    att = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    att_pen = max(0.0, att - ATT_MAX)
    return np.concatenate([eq, 10.0 * geom, [10.0 * att_pen]])

def solve(fn):
    # pitch toward wall: rotation about x negative
    rv0 = np.array([-np.deg2rad(15.0), 0.0, 0.0])
    p0 = np.array([0.0, 0.045, 1.60])
    R0 = Rotation.from_rotvec(rv0).as_matrix()
    q0 = fl.q_from_ee_target(p0, R0, SITE_TARGET)
    T0 = fn / max(1e-6, np.sin(np.deg2rad(15.0)))
    # vertical thrust must make up weight minus friction; a neutral initial guess
    ft0 = 0.0
    x0 = np.concatenate([p0, rv0, q0, np.full(4, T0 / 4.0), np.zeros(3), [ft0]])
    lb = np.concatenate([BASE_TARGET - 0.05, [-np.deg2rad(15)] * 3, [-np.pi] * 3,
                         [0.0] * 4, [-TAU_MAX] * 3, [-MU * fn]])
    ub = np.concatenate([BASE_TARGET + 0.05, [np.deg2rad(15)] * 3, [np.pi] * 3,
                         [THRUST_MAX] * 4, [TAU_MAX] * 3, [MU * fn]])
    res = least_squares(residual, x0, args=(fn,), bounds=(lb, ub), max_nfev=2000,
                        xtol=1e-12, ftol=1e-12, gtol=1e-12, verbose=0)
    return res

for fn in (5.0, 8.0):
    res = solve(fn)
    print("Fn", fn, "cost", res.cost, "optimality", res.optimality,
          "maxeq", np.max(np.abs(res.fun[:9])), "maxgeom", np.max(np.abs(res.fun[9:12])),
          "attpen", res.fun[12], "x", res.x)
