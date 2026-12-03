#!/usr/bin/env python3
"""P43-M: clean aligned C1 trace + 1 ms replay.

C1's recorded d.qacc is one mj_step behind the recorded state because the
trace samples after mj_step.  This script re-runs the identical C1 controller,
but calls mj_forward at each sampled state before mj_step, so state, per-rotor
force and qacc[6] share one timestamp.  Then it feeds the measured f_i(t) and
qacc[6](t) into the NMPC free-base model for a 1 ms replay.
"""
import csv
import json
import math

import numpy as np
import mujoco

import stage3_common as c
import stage3_nmpc as n
import stage42_audit as a
import stage41_nmpc as s41

PATH = c.ROOT / 'model' / 'underactuated_arm_stage4_nowall.xml'
OUT = c.ROOT.parent
DT = 0.001
ETA = math.radians(-90.0)


def state_from_qpos(d):
    return n.qpos_to_state(d)


def gen6_from_f(q, f):
    R = c.quat_to_rot(q)
    thrust_w = R @ np.array([0.0, 0.0, float(np.sum(f))])
    return np.r_[thrust_w, n.H_BODY4[1:4, :] @ np.asarray(f)]


def acc6(M6, b6, m13, gen6, eta_dd):
    return np.linalg.solve(M6, gen6 - b6 - m13 * float(eta_dd))


def deriv(x, f, eta_dd, M6, b6, m13):
    acc = acc6(M6, b6, m13, gen6_from_f(x[6:10], f), eta_dd)
    qw, qx, qy, qz = x[6:10]
    B = np.array([
        [-qx, -qy, -qz],
        [qw, -qz, qy],
        [qz, qw, -qx],
        [-qy, qx, qw],
    ])
    qdot = 0.5 * (B @ x[10:13])
    return np.r_[x[3:6], acc[0:3], qdot, acc[3:6], x[14], float(eta_dd)]


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    x0 = n.qpos_to_state(d)
    M6_0, b6_0, m13_0 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, np.array([0.0, 0.05, 1.0]), np.array([1, 0, 0, 0]),
                  ETA, 0.0, 0.0, 0.0, fh, M6_0, b6_0, m13_0, None)
    u0 = np.array(r['U'][:, 0])

    rows = []
    for k in range(51):
        # Same controls as C1 for the interval starting at this state.
        for i, aa in enumerate(aids):
            d.ctrl[aa] = float(u0[i])
        eta_dd_des = a.arm_pd_eta_dd(ETA, d)
        tau, _, _, _ = a.inverse_arm_tau(
            m, d, eta_dd_des, np.array([d.actuator_force[aa] for aa in aids]))
        d.ctrl[m.actuator('arm_motor').id] = tau
        # Align qacc/force/state at t=k ms without changing the trajectory.
        mujoco.mj_forward(m, d)
        mujoco.mj_subtreeVel(m, d)
        x = n.qpos_to_state(d)
        f = np.array([d.actuator_force[aa] for aa in aids])
        M6a, b6a, m13a = s41.state_mats(m, d)
        qacc = np.array(d.qacc[:6])
        eta_dd = float(d.qacc[6])
        gen = gen6_from_f(x[6:10], f)
        acc_frozen = acc6(M6_0, b6_0, m13_0, gen, eta_dd)
        acc_actual = acc6(M6a, b6a, m13a, gen, eta_dd)
        acc_exact = np.linalg.solve(M6a, np.array(d.qfrc_actuator[:6]) - b6a - m13a * eta_dd)
        rows.append({
            'k': k, 't_s': k * DT,
            'p_x': float(x[0]), 'p_y': float(x[1]), 'p_z': float(x[2]),
            'v_x': float(x[3]), 'v_y': float(x[4]), 'v_z': float(x[5]),
            'qw': float(x[6]), 'qx': float(x[7]), 'qy': float(x[8]), 'qz': float(x[9]),
            'wx': float(x[10]), 'wy': float(x[11]), 'wz': float(x[12]),
            'eta': float(x[13]), 'eta_dot': float(x[14]),
            'f0': float(f[0]), 'f1': float(f[1]), 'f2': float(f[2]), 'f3': float(f[3]),
            'f_sum': float(np.sum(f)),
            'eta_dd': eta_dd,
            'qacc_x': float(qacc[0]), 'qacc_y': float(qacc[1]), 'qacc_z': float(qacc[2]),
            'qacc_ax': float(qacc[3]), 'qacc_ay': float(qacc[4]), 'qacc_az': float(qacc[5]),
            'A_y': float(acc_frozen[1]), 'B_y': float(acc_actual[1]),
            'C_y': float(acc_exact[1]),
            'A_res': float(qacc[1] - acc_frozen[1]),
            'B_res': float(qacc[1] - acc_actual[1]),
            'C_res': float(qacc[1] - acc_exact[1]),
        })
        if k == 50:
            break
        mujoco.mj_step(m, d)

    # 1 ms replay from clean x0 with measured f_i(t) and eta_dd(t).
    x = state_from_qpos(d)
    # state_from_qpos(d) is x50; rebuild x0 from rows[0].
    x = np.array([rows[0][nm] for nm in
                  ['p_x', 'p_y', 'p_z', 'v_x', 'v_y', 'v_z',
                   'qw', 'qx', 'qy', 'qz', 'wx', 'wy', 'wz', 'eta', 'eta_dot']])
    replay = []
    for k in range(51):
        f = np.array([rows[k]['f0'], rows[k]['f1'], rows[k]['f2'], rows[k]['f3']])
        xd = deriv(x, f, rows[k]['eta_dd'], M6_0, b6_0, m13_0)
        replay.append({
            'k': k, 't_s': k * DT,
            'v_y_model': float(x[4]), 'a_y_model': float(xd[4]),
            'v_y_actual': float(rows[k]['v_y']),
            'a_y_actual': float(rows[k]['qacc_y']),
        })
        if k == 50:
            break
        x = x + DT * xd
        x[6:10] = x[6:10] / np.linalg.norm(x[6:10])

    valid = rows[:-1]
    summary = {
        'n_points': len(valid),
        'qacc_y_clean_mean': float(np.mean([x['qacc_y'] for x in valid])),
        'A_y_mean': float(np.mean([x['A_y'] for x in valid])),
        'B_y_mean': float(np.mean([x['B_y'] for x in valid])),
        'C_y_mean': float(np.mean([x['C_y'] for x in valid])),
        'A_res_mean': float(np.mean([x['A_res'] for x in valid])),
        'B_res_mean': float(np.mean([x['B_res'] for x in valid])),
        'C_res_mean': float(np.mean([x['C_res'] for x in valid])),
        'A_res_final': float(valid[-1]['A_res']),
        'B_res_final': float(valid[-1]['B_res']),
        'C_res_final': float(valid[-1]['C_res']),
        'max_abs_A_res': float(np.max(np.abs([x['A_res'] for x in valid]))),
        'max_abs_B_res': float(np.max(np.abs([x['B_res'] for x in valid]))),
        'max_abs_C_res': float(np.max(np.abs([x['C_res'] for x in valid]))),
        'replay_v_y_model_final': float(replay[-1]['v_y_model']),
        'replay_v_y_actual_final': float(replay[-1]['v_y_actual']),
        'replay_v_y_error_final': float(replay[-1]['v_y_model'] - replay[-1]['v_y_actual']),
        'replay_a_y_model_mean': float(np.mean([x['a_y_model'] for x in replay[:-1]])),
        'replay_a_y_actual_mean': float(np.mean([x['a_y_actual'] for x in replay[:-1]])),
        'replay_a_y_error_mean': float(np.mean([x['a_y_model'] - x['a_y_actual'] for x in replay[:-1]])),
        'closed_final': bool(abs(replay[-1]['v_y_model'] - replay[-1]['v_y_actual']) < 1e-4),
        'closed_pointwise': bool(np.max(np.abs([x['B_res'] for x in valid])) < 1e-4),
    }
    out = {'status': 'P43_M_CLEAN_FORCE_ETA_REPLAY', 'summary': summary,
           'rows': rows, 'replay': replay}
    with open(OUT / 'P43M_CLEAN_FORCE_ETA_REPLAY.json', 'w') as fh:
        json.dump(out, fh, indent=2)
    with open(OUT / 'P43M_CLEAN_FORCE_ETA_REPLAY.csv', 'w', newline='') as fh:
        keys = list(rows[0].keys()) + ['v_y_model', 'a_y_model', 'v_y_actual_replay', 'a_y_actual_replay']
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader()
        for i, r in enumerate(rows):
            w.writerow({**r, 'v_y_model': replay[i]['v_y_model'],
                        'a_y_model': replay[i]['a_y_model'],
                        'v_y_actual_replay': replay[i]['v_y_actual'],
                        'a_y_actual_replay': replay[i]['a_y_actual']})
    print(json.dumps(summary, indent=2))
    for i in [0, 1, 10, 20, 30, 40, 50]:
        print(json.dumps(rows[i], indent=2))


if __name__ == '__main__':
    main()
