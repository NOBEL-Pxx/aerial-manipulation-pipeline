import json
import math
from pathlib import Path

import casadi as ca
import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n
import stage4_nmpc as s4

OUT = Path(__file__).resolve().parent.parent
M7 = ca.MX.sym('M7', 7, 7)
B7 = ca.MX.sym('B7', 7)
X = ca.MX.sym('X', n.NX)
U = ca.MX.sym('U', n.NU)
F = ca.MX.sym('F', 4)
FN = ca.MX.sym('FN')
FR = ca.MX.sym('FR')
IC = ca.MX.sym('IC')
FD4 = ca.Function('fd4', [X, U, F, M7, B7, FN, FR, IC],
                  [s4.f_deriv4(X, U, F, M7, B7, FN, FR, IC)])


def att(q):
    return math.degrees(2 * math.acos(min(1.0, max(0.0, abs(float(q[0]))))))


def prepare(case):
    model, data = c.load(c.MODEL_STAGE3)
    eta0 = -90.0
    qvel = np.zeros(model.nv)
    eta_dot = 0.0
    if case == 'hover_fixed_arm':
        p, q, u, eta_cmd = np.array([0, 0, 1.0]), [1, 0, 0, 0], [2.13] * 4, -90.0
    elif case == 'joint_step':
        p, q, u, eta_cmd = np.array([0, 0, 1.0]), [1, 0, 0, 0], [2.13] * 4, -85.0
    elif case == 'base_pitch_arm':
        th = math.radians(10)
        p, q, u, eta_cmd = np.array([0, 0, 1.0]), [math.cos(th / 2), 0, math.sin(th / 2), 0], [2.13] * 4, -85.0
    elif case == 'lateral_diff':
        p, q, u, eta_cmd = np.array([0, 0, 1.0]), [1, 0, 0, 0], [2.30, 1.95, 1.95, 2.30], -90.0
        qvel[0] = 0.20
    elif case == 'initial_pitch':
        th = math.radians(15)
        p, q, u, eta_cmd = np.array([0, 0, 1.0]), [math.cos(th / 2), 0, math.sin(th / 2), 0], [2.13] * 4, -90.0
    else:
        raise ValueError(case)
    c.reset(model, data, z=float(p[2]), arm_deg=eta0)
    data.qpos[0:3] = p
    data.qpos[3:7] = q
    data.qpos[7] = math.radians(eta0)
    data.qvel[:] = qvel
    data.qvel[6] = eta_dot
    mujoco.mj_forward(model, data)
    aids = c.rotor_ids(model)
    f_eff = np.array([data.actuator_force[a] for a in aids])
    return model, data, u, eta_cmd, f_eff, aids


def simulate(case, nsteps=1):
    model, data, u, eta_cmd, f_eff, aids = prepare(case)
    M7v, b7v = s4.state_mats(model, data)
    x0 = n.qpos_to_state(data)
    x = np.array(x0).copy()
    f = np.array(f_eff).copy()
    ulag = np.array(u).copy()
    uu = np.array([*ulag, math.radians(eta_cmd)])
    for _ in range(nsteps):
        k1 = np.array(FD4(x, uu, f, M7v, b7v, 0.0, 0.0, 0.0)).ravel()
        k2 = np.array(FD4(x + 0.5 * 0.05 * k1, uu, f, M7v, b7v, 0.0, 0.0, 0.0)).ravel()
        k3 = np.array(FD4(x + 0.5 * 0.05 * k2, uu, f, M7v, b7v, 0.0, 0.0, 0.0)).ravel()
        k4 = np.array(FD4(x + 0.05 * k3, uu, f, M7v, b7v, 0.0, 0.0, 0.0)).ravel()
        x = x + 0.05 / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        f = f + s4.ALPHA_LAG * (ulag - f)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = u[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_eff[i]
    data.ctrl[model.actuator('arm_motor').id] = float(np.clip(
        n.ARM_KP * (math.radians(eta_cmd) - data.qpos[7]) - n.ARM_KD * data.qvel[6],
        -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
    for _ in range(int(round(nsteps * 0.05 / model.opt.timestep))):
        mujoco.mj_step(model, data)
    xm = n.qpos_to_state(data)
    dp = float(np.linalg.norm(x[0:3] - xm[0:3]))
    dv = float(np.linalg.norm(x[3:6] - xm[3:6]))
    dq = float(np.linalg.norm(np.array(x[6:10]) - np.array(xm[6:10])))
    da = abs(att(x[6:10]) - att(xm[6:10]))
    de = abs(float(x[13] - xm[13]))
    return {
        'case': case, 'steps': nsteps, 'dt_s': 0.05,
        'pos_err_m': dp, 'vel_err_mps': dv, 'quat_err': dq,
        'att_err_deg': da, 'eta_err_rad': de,
        'state_err_norm': float(np.linalg.norm(x - xm)),
        'x_pred': np.array(x).tolist(), 'x_mujoco': np.array(xm).tolist(),
    }


if __name__ == '__main__':
    cases = ['hover_fixed_arm', 'joint_step', 'base_pitch_arm', 'lateral_diff', 'initial_pitch']
    rows = []
    for case in cases:
        rows.append(simulate(case, 1))
        rows.append(simulate(case, 20))
    with (OUT / 'R2_STAGE4_MULTIBODY_TRACE.json').open('w', encoding='utf-8') as f:
        json.dump(rows, f, indent=2)
    for r in rows:
        print(f"{r['case']:<18} steps={r['steps']:>2} pos={r['pos_err_m']:.5f} "
              f"att={r['att_err_deg']:.4f} eta={r['eta_err_rad']:.5f} "
              f"state={r['state_err_norm']:.5f}")
