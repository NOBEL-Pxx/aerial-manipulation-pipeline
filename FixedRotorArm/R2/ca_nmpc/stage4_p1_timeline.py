import csv
import json
import math
import pickle
import numpy as np

import stage3_common as c
import stage3_g2 as g2

L = pickle.load(open('runs/stage3/G2.pkl', 'rb'))['logs']
rows = [r for r in L if 4.0 <= r['t'] <= 5.5]
surf = g2.SURFACE_P


def v_ref(t):
    h = 1e-4
    return (g2.base_ref(t + h) - g2.base_ref(t - h)) / (2 * h)


def flat(v):
    a = np.asarray(v).ravel()
    return [float(x) for x in a]


fields = [
    'time_s', 'p_true_x', 'p_true_y', 'p_true_z',
    'p_ref_x', 'p_ref_y', 'p_ref_z', 'v_true_x', 'v_true_y', 'v_true_z',
    'v_ref_x', 'v_ref_y', 'v_ref_z', 'q_true_w', 'q_true_x', 'q_true_y', 'q_true_z',
    'q_ref_w', 'q_ref_x', 'q_ref_y', 'q_ref_z', 'att_true_deg', 'att_ref_deg',
    'pe_true_x', 'pe_true_y', 'pe_true_z', 'pe_ref_x', 'pe_ref_y', 'pe_ref_z',
    'qacc_true_x', 'qacc_true_y', 'qacc_true_z',
    'alpha_true_x', 'alpha_true_y', 'alpha_true_z',
    'a_des_x', 'a_des_y', 'a_des_z', 'alpha_cmd_x', 'alpha_cmd_y', 'alpha_cmd_z',
    't_cmd_x', 't_cmd_y', 't_cmd_z', 'F_des',
    'f_cmd_1', 'f_cmd_2', 'f_cmd_3', 'f_cmd_4',
    'f_raw_1', 'f_raw_2', 'f_raw_3', 'f_raw_4',
    'f_actual_1', 'f_actual_2', 'f_actual_3', 'f_actual_4',
    'thrust_total_n', 'thrust_world_z_n', 'gravity_n', 'net_vertical_force_n',
    'net_vertical_acc_actual', 'net_vertical_acc_model',
    'a_model_residual_norm', 'alpha_residual_norm', 'allocation_residual_norm',
    'wrench_des_F', 'wrench_des_tx', 'wrench_des_ty', 'wrench_des_tz',
    'wrench_actual_F', 'wrench_actual_tx', 'wrench_actual_ty', 'wrench_actual_tz',
    'b3_des_x', 'b3_des_y', 'b3_des_z',
    'fn_true_n', 'fn_hat_n', 'fref_n', 'i_c', 'contact', 'motor_saturation',
    'nmpc_ok', 'nmpc_status', 'nmpc_solve_time_s', 'nmpc_iters',
    'nmpc_constraint_residual_norm', 'allocation_constraint_note'
]

with open('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/R2_STAGE4_PRECONTACT_TIMELINE.csv', 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f)
    w.writerow(fields)
    for r in rows:
        pb = r['p_ref']
        qref = [1.0, 0.0, 0.0, 0.0]
        pe_true = r['pe']
        pe_ref = r['pe_ref']
        qacc = r['a_actual']
        R = c.quat_to_rot(r['q'])
        thrust_world = R @ np.array([0.0, 0.0, float(np.sum(r['f_actual']))])
        gravity = 0.828 * 9.81
        net_force = thrust_world[2] - gravity
        tcmd = r['t_cmd']
        wd = r['wrench_desired']
        wa = r['wrench_actual']
        vals = [
            r['t'], *flat(r['p']), *flat(pb), *flat(r['v']), v_ref(r['t']), 0.0, 0.0,
            *flat(r['q']), *qref, math.degrees(2 * math.acos(min(1.0, abs(float(r['q'][0]))))), 0.0,
            *flat(pe_true), *flat(pe_ref),
            *flat(qacc), *flat(r['alpha_actual']),
            *flat(r['a_des']), *flat(r['alpha_cmd']),
            *flat(tcmd), r['F_des'],
            *flat(r['f_cmd']), *flat(r['f_raw']), *flat(r['f_actual']),
            float(np.sum(r['f_actual'])), float(thrust_world[2]), gravity, float(net_force),
            float(qacc[2]), float(net_force / 0.828),
            float(np.linalg.norm(np.array(qacc) - np.array(r['a_des']))),
            float(np.linalg.norm(np.array(r['alpha_actual']) - np.array(r['alpha_cmd']))),
            float(np.linalg.norm(r['allocation_residual'])),
            float(wd[0]), float(wd[1]), float(wd[2]), float(wd[3]),
            float(wa[0]), float(wa[1]), float(wa[2]), float(wa[3]),
            *flat(r['b3_des']),
            float(r['fn_true']), float(r['fn_hat']), float(r['fref']), float(r['i_c']),
            int(r['contact']), int(r['motor_saturation']), int(r['nmpc_ok']), r['nmpc_status'],
            float(r['nmpc_solve_time']), int(r['nmpc_iters']), '', 'NOT_LOGGED_IN_STAGE3_PKL'
        ]
        w.writerow(vals)

# earliest sustained residual / allocation error, 0.1 s rolling RMS
t = np.array([r['t'] for r in rows])
res = np.array([np.linalg.norm(np.array(r['a_actual']) - np.array(r['a_des'])) for r in rows])
alloc = np.array([np.linalg.norm(r['allocation_residual']) for r in rows])
att = np.array([math.degrees(2 * math.acos(min(1.0, abs(float(r['q'][0]))))) for r in rows])
sat = np.array([r['motor_saturation'] for r in rows])
mean_res = np.convolve(res, np.ones(50) / 50, mode='valid')
mean_alloc = np.convolve(alloc, np.ones(50) / 50, mode='valid')


def first_sustained(arr, threshold, tarr, win=50):
    idx = np.where(arr >= threshold)[0]
    return float(tarr[idx[0] + win - 1]) if idx.size else None


audit = {
    'window_s': [4.0, 5.5],
    'samples_2ms': len(rows),
    'earliest_sustained_a_residual_gt_0.5_s': first_sustained(mean_res, 0.5, t),
    'earliest_sustained_a_residual_gt_1.0_s': first_sustained(mean_res, 1.0, t),
    'earliest_sustained_alloc_residual_gt_0.05_s': first_sustained(mean_alloc, 0.05, t),
    'first_att_12deg_s': float(t[np.argmax(att >= 12.0)]) if np.any(att >= 12.0) else None,
    'first_saturation_s': float(t[np.argmax(sat > 0)]) if np.any(sat > 0) else None,
    'max_a_residual_norm': float(res.max()),
    'max_alloc_residual_norm': float(alloc.max()),
}
with open('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2/stage4_p1_audit_tmp.json', 'w', encoding='utf-8') as f:
    json.dump(audit, f, indent=2)
print(json.dumps(audit, indent=2))
