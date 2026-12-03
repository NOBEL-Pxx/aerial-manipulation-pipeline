#!/usr/bin/env python3
"""P43-L: aligned exact-wrench audit.

Purpose: after the one-step d.qacc shift, compare three base-acceleration
constructions at the same state x_k:
A. NMPC `gen6` + frozen M6/b6/m13 + measured eta_dd[k+1]
B. NMPC `gen6` + actual M6/b6/m13 + measured eta_dd[k+1]
C. exact `qfrc_actuator[0:6]` + actual M6/b6/m13 + measured eta_dd[k+1]
against the aligned measured base qacc qacc_y[k+1].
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
ETA = math.radians(-90.0)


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


def main():
    m, d, aids, fh, adr = a.model_setup(PATH)
    c1 = read_csv(OUT / 'P43C_BASE_COM_TRACE.csv')
    pi = read_csv(OUT / 'P43I_SAME_STATE_MATRIX.csv')
    assert len(c1) == 51 and len(pi) == 51

    fs = np.array([[float(x['f0']), float(x['f1']), float(x['f2']), float(x['f3'])]
                   for x in pi])
    eta_lag = np.array([float(x['eta_dd']) for x in pi])
    qacc_lag = np.array([float(x['qacc_y']) for x in pi])
    # d.qacc[k+1] is the acceleration at state x_k; row k is one step behind.
    eta_align = np.r_[eta_lag[1:], eta_lag[-1]]
    qacc_align = np.r_[qacc_lag[1:], qacc_lag[-1]]

    # Reconstruct exact aligned state, matrices and qfrc_actuator.
    M6_0, b6_0, m13_0 = s41.state_mats(m, d)
    records = []
    for k in range(51):
        x = state_from_c1(c1[k])
        d.qpos[:3] = x[0:3]
        d.qpos[3:7] = x[6:10]
        d.qpos[7] = x[13]
        d.qvel[:3] = x[3:6]
        d.qvel[3:6] = x[10:13]
        d.qvel[6] = x[14]
        for i, aa in enumerate(aids):
            d.ctrl[aa] = float(fs[k][i])
            d.act[adr[i]] = float(fs[k][i])
        eta_dd_des = a.arm_pd_eta_dd(ETA, d)
        tau, _, _, _ = a.inverse_arm_tau(m, d, eta_dd_des, fs[k])
        d.ctrl[m.actuator('arm_motor').id] = float(tau)
        mujoco.mj_forward(m, d)
        M6a, b6a, m13a = s41.state_mats(m, d)
        qacc_exact = np.array(d.qacc[:6])
        qfrc_act = np.array(d.qfrc_actuator[:6])
        gen = gen6_from_f(x[6:10], fs[k])
        # A: NMPC force map + frozen matrices.
        accA = np.linalg.solve(M6_0, gen - b6_0 - m13_0 * eta_align[k])
        # B: NMPC force map + actual matrices.
        accB = np.linalg.solve(M6a, gen - b6a - m13a * eta_align[k])
        # C: exact generalized actuator wrench + actual matrices.
        accC = np.linalg.solve(M6a, qfrc_act - b6a - m13a * eta_align[k])
        records.append({
            'k': k, 't_s': k * 0.001,
            'f_sum': float(np.sum(fs[k])),
            'eta_dd_align': float(eta_align[k]),
            'qacc_y_align': float(qacc_align[k]),
            'qacc_y_exact': float(qacc_exact[1]),
            'qacc_joint_exact': float(d.qacc[6]),
            'qacc_alpha_x_exact': float(qacc_exact[3]),
            'gen6_x': float(gen[0]), 'gen6_y': float(gen[1]), 'gen6_z': float(gen[2]),
            'gen6_tx': float(gen[3]), 'gen6_ty': float(gen[4]), 'gen6_tz': float(gen[5]),
            'qfrc_act_x': float(qfrc_act[0]), 'qfrc_act_y': float(qfrc_act[1]),
            'qfrc_act_z': float(qfrc_act[2]), 'qfrc_act_tx': float(qfrc_act[3]),
            'qfrc_act_ty': float(qfrc_act[4]), 'qfrc_act_tz': float(qfrc_act[5]),
            'A_y': float(accA[1]), 'B_y': float(accB[1]), 'C_y': float(accC[1]),
            'A_res': float(qacc_align[k] - accA[1]),
            'B_res': float(qacc_align[k] - accB[1]),
            'C_res': float(qacc_align[k] - accC[1]),
        })

    valid = records[:-1]
    summary = {
        'n_points': len(valid),
        'qacc_y_align_mean': float(np.mean([r['qacc_y_align'] for r in valid])),
        'qacc_y_exact_mean': float(np.mean([r['qacc_y_exact'] for r in valid])),
        'A_y_mean': float(np.mean([r['A_y'] for r in valid])),
        'B_y_mean': float(np.mean([r['B_y'] for r in valid])),
        'C_y_mean': float(np.mean([r['C_y'] for r in valid])),
        'A_res_mean': float(np.mean([r['A_res'] for r in valid])),
        'B_res_mean': float(np.mean([r['B_res'] for r in valid])),
        'C_res_mean': float(np.mean([r['C_res'] for r in valid])),
        'A_res_final': float(valid[-1]['A_res']),
        'B_res_final': float(valid[-1]['B_res']),
        'C_res_final': float(valid[-1]['C_res']),
        'max_abs_A_res': float(np.max(np.abs([r['A_res'] for r in valid]))),
        'max_abs_B_res': float(np.max(np.abs([r['B_res'] for r in valid]))),
        'max_abs_C_res': float(np.max(np.abs([r['C_res'] for r in valid]))),
    }
    out = {'status': 'P43_L_EXACT_WRENCH_AUDIT', 'summary': summary, 'rows': records}
    with open(OUT / 'P43L_EXACT_WRENCH_AUDIT.json', 'w') as fh:
        json.dump(out, fh, indent=2)
    with open(OUT / 'P43L_EXACT_WRENCH_AUDIT.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(records[0].keys())); w.writeheader(); w.writerows(records)
    print(json.dumps(summary, indent=2))
    for i in [0, 1, 10, 20, 30, 40, 49]:
        print(json.dumps(records[i], indent=2))


if __name__ == '__main__':
    main()
