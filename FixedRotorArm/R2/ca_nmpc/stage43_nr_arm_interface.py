#!/usr/bin/env python3
"""P43-NR: corrected arm interface, two clean 50 ms tests.

NR-2 separates:
  fixed_eta: eta_cmd = ETA = -90 deg, joint held at its initial angle
  full_u0:   eta_cmd = u0[4] from the NMPC solution (full five-dimensional u0)

NR-3/NR-4 reruns MuJoCo from the same initial state instead of reusing P43-M.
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
P_REF = np.array([0.0, 0.05, 1.0])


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


def solve_u0():
    m, d, aids, fh, adr = a.model_setup(PATH)
    x0 = n.qpos_to_state(d)
    M6, b6, m13 = s41.state_mats(m, d)
    opt = s41.NMPC4(use_ee=True)
    r = opt.solve(x0, P_REF, np.array([1, 0, 0, 0]), ETA, 0.0, 0.0, 0.0,
                  fh, M6, b6, m13, None)
    return np.asarray(r['U'][:, 0]).copy(), x0, M6, b6, m13, r, fh


def run_case(case, eta_cmd_mode, u0, x0, M6_0, b6_0, m13_0, f_eff0):
    m, d, aids, fh, adr = a.model_setup(PATH)
    arm = m.actuator('arm_motor').id
    rows = []
    for k in range(51):
        for i, aa in enumerate(aids):
            d.ctrl[aa] = float(u0[i])
        mujoco.mj_forward(m, d)
        f = np.array([d.actuator_force[aa] for aa in aids])
        eta_cmd = ETA if eta_cmd_mode == 'fixed_eta' else float(u0[4])
        eta_dd_des = a.arm_pd_eta_dd(eta_cmd, d)
        tau, _, _, _ = a.inverse_arm_tau(m, d, eta_dd_des, f)
        d.ctrl[arm] = float(tau)
        mujoco.mj_forward(m, d)
        x = n.qpos_to_state(d)
        qacc = np.array(d.qacc[:7]).copy()
        qvel = np.array(d.qvel[:7]).copy()
        qpos = np.array(d.qpos).copy()
        M6a, b6a, m13a = s41.state_mats(m, d)
        gen = gen6_from_f(x[6:10], f)
        A = acc6(M6_0, b6_0, m13_0, gen, qacc[6])
        B = acc6(M6a, b6a, m13a, gen, qacc[6])
        rows.append({
            'k': k, 't_s': k * DT,
            'case': case, 'eta_cmd': float(eta_cmd),
            'eta': float(x[13]), 'eta_dot': float(x[14]),
            'eta_dd_des': float(eta_dd_des), 'qacc_joint': float(qacc[6]),
            'tau_arm': float(tau),
            'f0': float(f[0]), 'f1': float(f[1]), 'f2': float(f[2]), 'f3': float(f[3]),
            'f_sum': float(np.sum(f)),
            'p_x': float(x[0]), 'p_y': float(x[1]), 'p_z': float(x[2]),
            'v_x': float(x[3]), 'v_y': float(x[4]), 'v_z': float(x[5]),
            'qw': float(x[6]), 'qx': float(x[7]), 'qy': float(x[8]), 'qz': float(x[9]),
            'wx': float(x[10]), 'wy': float(x[11]), 'wz': float(x[12]),
            'qacc_x': float(qacc[0]), 'qacc_y': float(qacc[1]), 'qacc_z': float(qacc[2]),
            'qacc_ax': float(qacc[3]), 'qacc_ay': float(qacc[4]), 'qacc_az': float(qacc[5]),
            'A_y': float(A[1]), 'B_y': float(B[1]),
            'A_res': float(qacc[1] - A[1]), 'B_res': float(qacc[1] - B[1]),
            'qvel_y_after': float(qvel[4]),
        })
        if k == 50:
            break
        mujoco.mj_step(m, d)

    # Replay with the same measured f_i and qacc[6] from this new run.
    x = np.array([rows[0]['p_x'], rows[0]['p_y'], rows[0]['p_z'],
                  rows[0]['v_x'], rows[0]['v_y'], rows[0]['v_z'],
                  rows[0]['qw'], rows[0]['qx'], rows[0]['qy'], rows[0]['qz'],
                  rows[0]['wx'], rows[0]['wy'], rows[0]['wz'],
                  rows[0]['eta'], rows[0]['eta_dot']])
    replay = []
    for k in range(51):
        f = np.array([rows[k]['f0'], rows[k]['f1'], rows[k]['f2'], rows[k]['f3']])
        xd = deriv(x, f, rows[k]['qacc_joint'], M6_0, b6_0, m13_0)
        replay.append({'k': k, 'v_y_model': float(x[4]), 'a_y_model': float(xd[4]),
                       'v_y_actual': float(rows[k]['v_y']),
                       'a_y_actual': float(rows[k]['qacc_y'])})
        if k == 50:
            break
        x = x + DT * xd
        x[6:10] = x[6:10] / np.linalg.norm(x[6:10])

    def replay_fixed(f_seq, eta_seq):
        xr = x0.copy()
        ays = []
        for k in range(50):
            xd = deriv(xr, f_seq[k], eta_seq[k], M6_0, b6_0, m13_0)
            ays.append(float(xd[4]))
            xr = xr + DT * xd
            xr[6:10] = xr[6:10] / np.linalg.norm(xr[6:10])
        return {'v_y_final': float(xr[4]), 'a_y_mean': float(np.mean(ays))}

    pd_seq = [r['eta_dd_des'] for r in rows[:50]]
    qacc_seq = [r['qacc_joint'] for r in rows[:50]]
    actual_f = [[r['f0'], r['f1'], r['f2'], r['f3']] for r in rows[:50]]
    const_ff = [list(f_eff0) for _ in range(50)]
    decomp = {
        'nmpc_const_ff_pd': replay_fixed(const_ff, pd_seq),
        'actual_f_pd': replay_fixed(actual_f, pd_seq),
        'actual_f_qacc': replay_fixed(actual_f, qacc_seq),
        'actual_mujoco': {'v_y_final': float(rows[-1]['v_y']),
                          'a_y_mean': float(np.mean([r['qacc_y'] for r in rows[:50]]))},
    }

    valid = rows[:-1]
    qacc_y = [r['qacc_y'] for r in valid]
    qacc_joint = [r['qacc_joint'] for r in valid]
    eta_dd = [r['eta_dd_des'] for r in valid]
    summary = {
        'case': case,
        'eta_cmd_mode': eta_cmd_mode,
        'eta_cmd_first': rows[0]['eta_cmd'],
        'eta_cmd_last': rows[-1]['eta_cmd'],
        'eta_dd_des_first': rows[0]['eta_dd_des'],
        'eta_dd_des_mean': float(np.mean(eta_dd)),
        'qacc_joint_mean': float(np.mean(qacc_joint)),
        'max_abs_qacc_joint_minus_des': float(np.max(np.abs(
            [r['qacc_joint'] - r['eta_dd_des'] for r in valid]))),
        'qacc_y_mean': float(np.mean(qacc_y)),
        'v_y_final': float(rows[-1]['v_y']),
        'integral_qacc_y': float(np.sum(qacc_y) * DT),
        'integral_qacc_y_error': float(np.sum(qacc_y) * DT - rows[-1]['v_y']),
        'Qacc_y_integral_minus_final': float(np.sum(qacc_y) * DT - rows[-1]['v_y']),
        'eta_dot_final': float(rows[-1]['eta_dot']),
        'integral_eta_dd': float(np.sum(eta_dd) * DT),
        'integral_eta_dd_error': float(np.sum(eta_dd) * DT - rows[-1]['eta_dot']),
        'A_y_mean': float(np.mean([r['A_y'] for r in valid])),
        'B_y_mean': float(np.mean([r['B_y'] for r in valid])),
        'A_res_mean': float(np.mean([r['A_res'] for r in valid])),
        'B_res_mean': float(np.mean([r['B_res'] for r in valid])),
        'max_abs_A_res': float(np.max(np.abs([r['A_res'] for r in valid]))),
        'max_abs_B_res': float(np.max(np.abs([r['B_res'] for r in valid]))),
        'replay_v_y_model_final': float(replay[-1]['v_y_model']),
        'replay_v_y_actual_final': float(replay[-1]['v_y_actual']),
        'replay_v_y_error_final': float(replay[-1]['v_y_model'] - replay[-1]['v_y_actual']),
        'replay_a_y_model_mean': float(np.mean([r['a_y_model'] for r in replay[:-1]])),
        'replay_a_y_actual_mean': float(np.mean([r['a_y_actual'] for r in replay[:-1]])),
        'replay_a_y_error_mean': float(np.mean([r['a_y_model'] - r['a_y_actual'] for r in replay[:-1]])),
        'decomposition': decomp,
    }
    return rows, replay, summary


def write_csv(path, rows, replay):
    keys = list(rows[0].keys()) + ['v_y_model', 'a_y_model']
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        for i, r in enumerate(rows):
            w.writerow({**r, 'v_y_model': replay[i]['v_y_model'],
                        'a_y_model': replay[i]['a_y_model']})


def main():
    u0, x0, M6_0, b6_0, m13_0, r, fh = solve_u0()
    f_eff0 = np.array(r['F'][:, 0]) + s41.FIRST_STEP_FORCE_FRACTION * (u0[:4] - np.array(r['F'][:, 0]))
    print('u0', u0, 'sum', float(np.sum(u0[:4])))
    print('f_eff0', f_eff0)
    out = {'u0': u0.tolist(), 'eta_ref': ETA,
           'nmpc_v_y_next': float(r['X'][4, 1]) if 'X' in r else None,
           'f_eff0': f_eff0.tolist(), 'm13_0': m13_0.tolist(),
           'cases': {}}
    all_rows = {}
    for case, mode in [('joint_fixed_eta', 'fixed_eta'),
                       ('full_u0', 'full_u0')]:
        rows, replay, summary = run_case(case, mode, u0, x0, M6_0, b6_0, m13_0, f_eff0)
        all_rows[case] = rows
        write_csv(OUT / f'P43NR_{case}_50MS.csv', rows, replay)
        out['cases'][case] = summary
        print(json.dumps(summary, indent=2))
    with open(OUT / 'P43NR_SUMMARY.json', 'w') as fh:
        json.dump(out, fh, indent=2)


if __name__ == '__main__':
    main()
