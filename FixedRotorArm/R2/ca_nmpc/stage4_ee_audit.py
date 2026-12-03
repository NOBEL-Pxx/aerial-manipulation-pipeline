import json
import math
from pathlib import Path

import numpy as np

import stage3_common as c

OUT = Path(__file__).resolve().parent.parent


def att(q):
    return math.degrees(2 * math.acos(min(1.0, max(0.0, abs(float(q[0]))))))


def ee_offset(eta):
    return np.array([0.05 + 0.205 * math.cos(eta), 0.0, -0.205 * math.sin(eta)])


def ee_axis(eta):
    return np.array([math.cos(eta), 0.0, -math.sin(eta)])


def load(name):
    import pickle
    with open(Path(__file__).resolve().parent / 'runs' / 'stage3' / name, 'rb') as f:
        return pickle.load(f)


def audit(fail, ref):
    logs = fail['logs']
    summary = fail['summary']
    t = np.array([r['t'] for r in logs])
    first_sat = float(t[np.argmax([r['motor_saturation'] > 0 for r in logs])])
    rows = []
    for r in logs:
        R = c.quat_to_rot(r['q'])
        pe = r['p'] + R @ ee_offset(r['eta'])
        pe_ref = r['p_ref'] + ee_offset(r['eta_ref'])
        ne = R @ ee_axis(r['eta'])
        ne_ref = ee_axis(r['eta_ref'])
        e_ee = pe - pe_ref
        e_n = ne - ne_ref
        rows.append({
            't': r['t'], 'att_deg': att(r['q']), 'sat': r['motor_saturation'],
            'f_max': float(np.max(r['f_actual'])), 'f_raw_max': float(np.max(r['f_raw'])),
            'e_ee_norm': float(np.linalg.norm(e_ee)), 'e_n_norm': float(np.linalg.norm(e_n)),
            'ee_cost': float(200.0 * np.dot(e_ee, e_ee)),
            'normal_cost': float(200.0 * np.dot(e_n, e_n)),
            'alpha_cmd_norm': float(np.linalg.norm(r['alpha_cmd'])),
            'alloc_res_norm': float(np.linalg.norm(r['allocation_residual'])),
            'tau_m12_norm': float(np.linalg.norm(r['tau_term_m12'])),
            't_m12_norm': float(np.linalg.norm(r['t_term_m12'])),
            't_m13_norm': float(np.linalg.norm(r['t_term_m13'])),
            'tau_m23_norm': float(np.linalg.norm(r['tau_term_m23'])),
            'eta_err': float(r['eta'] - r['eta_ref']),
        })
    idx = int(np.argmin(np.abs(t - first_sat)))
    pre = [x for x in rows if x['t'] <= first_sat]
    first_ee = min(pre, key=lambda x: x['e_ee_norm'] > 0.02) if False else None
    # earliest threshold crossings
    def first_cross(key, th):
        for x in rows:
            if x[key] >= th:
                return x['t']
        return None
    out = {
        'fail_summary': summary,
        'first_saturation_s': first_sat,
        'first_att_12deg_s': first_cross('att_deg', 12.0),
        'first_ee_2cm_s': first_cross('e_ee_norm', 0.02),
        'first_normal_0p1_s': first_cross('e_n_norm', 0.1),
        'first_alpha_cmd_50_s': first_cross('alpha_cmd_norm', 50.0),
        'at_first_sat': rows[idx],
        'maxima': {
            'max_att_deg': max(x['att_deg'] for x in rows),
            'max_ee_norm': max(x['e_ee_norm'] for x in rows),
            'max_normal_norm': max(x['e_n_norm'] for x in rows),
            'max_alpha_cmd': max(x['alpha_cmd_norm'] for x in rows),
            'max_alloc_res': max(x['alloc_res_norm'] for x in rows),
            'max_t_m12': max(x['t_m12_norm'] for x in rows),
            'max_tau_m12': max(x['tau_m12_norm'] for x in rows),
        },
    }
    if ref:
        # closest sample in passing use_ee=False run
        rlogs = ref['logs']
        rt = np.array([x['t'] for x in rlogs])
        j = int(np.argmin(np.abs(rt - first_sat)))
        rr = rlogs[j]
        R = c.quat_to_rot(rr['q'])
        pe = rr['p'] + R @ ee_offset(rr['eta'])
        pe_ref = rr['p_ref'] + ee_offset(rr['eta_ref'])
        out['reference_use_ee_false_at_same_t'] = {
            't': rr['t'], 'att_deg': att(rr['q']), 'sat': rr['motor_saturation'],
            'f_max': float(np.max(rr['f_actual'])),
            'ee_norm': float(np.linalg.norm(pe - pe_ref)),
            'alpha_cmd_norm': float(np.linalg.norm(rr['alpha_cmd'])),
            'alloc_res_norm': float(np.linalg.norm(rr['allocation_residual'])),
        }
    return out, rows


def main():
    fail = load('G1-C_EE_FAIL.pkl')
    ref = load('G1-C.pkl')
    out, rows = audit(fail, ref)
    with (OUT / 'ca_nmpc' / 'stage4_ee_audit_tmp.json').open('w', encoding='utf-8') as f:
        json.dump(out, f, indent=2)
    print(json.dumps(out, indent=2))
    with (OUT / 'R2_STAGE4_EE_COST_TRACE.csv').open('w', newline='', encoding='utf-8') as f:
        import csv
        w = csv.writer(f)
        w.writerow(list(rows[0].keys()))
        for r in rows:
            w.writerow([r[k] for k in rows[0]])


if __name__ == '__main__':
    main()
