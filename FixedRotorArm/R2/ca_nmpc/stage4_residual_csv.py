import csv
from pathlib import Path

import numpy as np

ROOT = Path('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2')
src = ROOT / 'R2_STAGE4_PRECONTACT_TIMELINE.csv'
dst = ROOT / 'R2_STAGE4_NMPC_INDI_RESIDUALS.csv'

rows = list(csv.DictReader(open(src, newline='', encoding='utf-8')))
out = []
for r in rows:
    a_act = np.array([float(r[f'qacc_true_{k}']) for k in 'xyz'])
    a_des = np.array([float(r[f'a_des_{k}']) for k in 'xyz'])
    alpha_act = np.array([float(r[f'alpha_true_{k}']) for k in 'xyz'])
    alpha_cmd = np.array([float(r[f'alpha_cmd_{k}']) for k in 'xyz'])
    out.append({
        'time_s': float(r['time_s']),
        'phase': 'PRECONTACT',
        'att_deg': float(r['att_true_deg']),
        'accel_residual_norm': float(np.linalg.norm(a_act - a_des)),
        'alpha_residual_norm': float(np.linalg.norm(alpha_act - alpha_cmd)),
        'allocation_residual_norm': float(r['allocation_residual_norm']),
        'model_residual_norm': float(r['a_model_residual_norm']),
        'alpha_model_residual_norm': float(r['alpha_residual_norm']),
        'alpha_cmd_norm': float(np.linalg.norm(alpha_cmd)),
        'saturation': int(r['motor_saturation']),
        'contact': int(r['contact']),
        'nmpc_ok': r['nmpc_ok'],
    })

with open(dst, 'w', newline='', encoding='utf-8') as f:
    w = csv.DictWriter(f, fieldnames=list(out[0]))
    w.writeheader()
    w.writerows(out)

# rolling 0.1 s RMS crossings, row spacing 0.002 s
t = np.array([x['time_s'] for x in out])
for key in ['accel_residual_norm', 'alpha_residual_norm', 'allocation_residual_norm', 'model_residual_norm']:
    v = np.array([x[key] for x in out])
    w = 50
    rms = np.array([np.sqrt(np.mean(v[max(0, i - w + 1):i + 1] ** 2)) for i in range(len(v))])
    cross = {th: float(t[np.argmax(rms > th)]) if np.any(rms > th) else None for th in (0.1, 0.5, 1.0)}
    print(key, 'max', float(v.max()), 'rolling_cross', cross)
print('rows', len(out), 'bytes', dst.stat().st_size)
