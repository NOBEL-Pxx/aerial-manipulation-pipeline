#!/usr/bin/env python3
"""P43-K: 1 ms replay with actual per-rotor forces and measured joint acceleration.

Two questions:
1. Is the remaining lateral residual caused by the one-step timestamp lag of
   d.qacc (measured after mj_step, at the previous state)?
2. With the lag removed, does actual f_i(t) + measured qacc[6](t) reproduce
   base qacc / base v_y within 1e-4?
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


def read_csv(path):
    with open(path, newline='') as fh:
        return list(csv.DictReader(fh))


def state_from_c1(row):
    p = np.array([float(row['base_p_x']), float(row['base_p_y']), float(row['base_p_z'])])
    v = np.array([float(row['base_v_x']), float(row['base_v_y']), float(row['base_v_z'])])
    q = np.array([float(row['base_q_w']), float(row['base_q_x']),
                  float(row['base_q_y']), float(row['base_q_z'])])
    w = np.array([float(row['base_omega_x']), float(row['base_omega_y']),
                  float(row['base_omega_z'])])
    eta = float(row['eta'])
    eta_dot = float(row['eta_dot'])
    return np.r_[p, v, q, w, eta, eta_dot]


def gen6_from_f(q, f):
    R = c.quat_to_rot(q)
    thrust_w = R @ np.array([0.0, 0.0, float(np.sum(f))])
    return np.r_[thrust_w, n.H_BODY4[1:4, :] @ np.asarray(f)]


def acc6_from_gen(M6, b6, m13, gen6, eta_dd):
    return np.linalg.solve(M6, gen6 - b6 - m13 * float(eta_dd))


def deriv(x, f, eta_dd, M6, b6, m13):
    p, v, q, w, eta, eta_dot = x[0:3], x[3:6], x[6:10], x[10:13], x[13], x[14]
    acc = acc6_from_gen(M6, b6, m13, gen6_from_f(q, f), eta_dd)
    qw, qx, qy, qz = q
    B = np.array([
        [-qx, -qy, -qz],
        [qw, -qz, qy],
        [qz, qw, -qx],
        [-qy, qx, qw],
    ])
    qdot = 0.5 * (B @ w)
    return np.r_[v, acc[0:3], qdot, acc[3:6], eta_dot, float(eta_dd)]


def quat_normalize(q):
    return q / np.linalg.norm(q)


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    M6, b6, m13 = s41.state_mats(m, d)

    c1 = read_csv(OUT / 'P43C_BASE_COM_TRACE.csv')
    pi = read_csv(OUT / 'P43I_SAME_STATE_MATRIX.csv')
    assert len(c1) == 51 and len(pi) == 51

    fs = np.array([[float(x['f0']), float(x['f1']), float(x['f2']), float(x['f3'])]
                   for x in pi])
    eta_lag = np.array([float(x['eta_dd']) for x in pi])
    # d.qacc[k] is the acceleration at x_{k-1}; shift by one for x_k.
    eta_align = np.r_[eta_lag[1:], eta_lag[-1]]
    base_ay_lag = np.array([float(x['base_a_y']) for x in c1])
    base_ay_align = np.r_[base_ay_lag[1:], base_ay_lag[-1]]

    # Pointwise residual at x_k, with lag and aligned eta_dd.
    point = []
    for k in range(50):
        x = state_from_c1(c1[k])
        for tag, eta_dd in [('lag', eta_lag[k]), ('align', eta_align[k])]:
            acc = acc6_from_gen(M6, b6, m13, gen6_from_f(x[6:10], fs[k]), eta_dd)
            point.append({
                'k': k, 'mode': tag,
                'a_y_model': float(acc[1]),
                'a_z_model': float(acc[2]),
                'alpha_x_model': float(acc[3]),
                'a_y_actual_lag': float(base_ay_lag[k]),
                'a_y_actual_align': float(base_ay_align[k]),
                'residual_lag': float(base_ay_lag[k] - acc[1]),
                'residual_align': float(base_ay_align[k] - acc[1]),
            })

    # 1 ms Euler replay from C1 x0. Use eta_align[k] over [k,k+1].
    def replay(eta_series, mode):
        x = state_from_c1(c1[0]).copy()
        rows = []
        for k in range(51):
            xd = deriv(x, fs[k], eta_series[k], M6, b6, m13)
            rows.append({
                'k': k, 't_s': k * DT,
                'p_y_model': float(x[1]), 'v_y_model': float(x[4]),
                'a_y_model': float(xd[4]),
                'alpha_x_model': float(xd[10]),
                'v_y_actual': float(c1[k]['base_v_y']),
                'a_y_actual': float(c1[k]['base_a_y']),
            })
            if k == 50:
                break
            x = x + DT * xd
            x[6:10] = quat_normalize(x[6:10])
        return rows

    lag_rows = replay(eta_lag, 'lag')
    align_rows = replay(eta_align, 'align')

    def summarize(rows, label, point_mode):
        sub = [p for p in point if p['mode'] == point_mode]
        return {
            'label': label,
            'pointwise_residual_align_mean': float(np.mean([p['residual_align'] for p in sub])),
            'pointwise_residual_align_final': float(sub[-1]['residual_align']),
            'pointwise_residual_lag_mean': float(np.mean([p['residual_lag'] for p in sub])),
            'replay_v_y_final': float(rows[-1]['v_y_model']),
            'replay_v_y_actual_final': float(rows[-1]['v_y_actual']),
            'replay_v_y_error_final': float(rows[-1]['v_y_model'] - rows[-1]['v_y_actual']),
            'replay_a_y_mean': float(np.mean([r['a_y_model'] for r in rows[:-1]])),
            'replay_a_y_actual_mean': float(np.mean([r['a_y_actual'] for r in rows[:-1]])),
            'replay_a_y_error_mean': float(np.mean([r['a_y_model'] - r['a_y_actual'] for r in rows[:-1]])),
        }

    out = {
        'status': 'P43_K_FORCE_ETA_ALIGNMENT_TEST',
        'eta_shift': 'eta_dd[k+1] used at state k; d.qacc is one mj_step behind',
        'pointwise_align': summarize(align_rows, 'align', 'align'),
        'pointwise_lag': summarize(lag_rows, 'lag', 'lag'),
        'rows_lag': lag_rows,
        'rows_align': align_rows,
        'pointwise_rows': point,
    }
    with open(OUT / 'P43K_FORCE_ETA_REPLAY.json', 'w') as fh:
        json.dump(out, fh, indent=2)
    with open(OUT / 'P43K_FORCE_ETA_REPLAY.csv', 'w', newline='') as fh:
        keys = list(align_rows[0].keys()) + ['v_y_lag_model', 'a_y_lag_model']
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader()
        for i, r in enumerate(align_rows):
            w.writerow({**r, 'v_y_lag_model': lag_rows[i]['v_y_model'],
                        'a_y_lag_model': lag_rows[i]['a_y_model']})

    print(json.dumps(out['pointwise_align'], indent=2))
    print(json.dumps(out['pointwise_lag'], indent=2))


if __name__ == '__main__':
    main()
