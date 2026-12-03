import csv, json, pickle
from pathlib import Path
import numpy as np
R = Path('/mnt/c/Users/Administrator/Documents/ChatGPT/青苗计划/FixedRotorArm/R2')
RUN = R / 'ca_nmpc' / 'runs' / 'stage4'
rows = []
for case in ('G1-A', 'G1-B', 'G1-C', 'G1-D'):
    d = pickle.load(open(RUN / f'{case}.pkl', 'rb'))
    logs = d['logs']; s = d['summary']
    groups = []; last = None
    for i, r in enumerate(logs):
        if last is None or r['nmpc_solve_time'] != last:
            groups.append([i]); last = r['nmpc_solve_time']
        else:
            groups[-1].append(i)
    solves = len(groups)
    fail_solves = sum(1 for g in groups if not logs[g[0]]['nmpc_ok'])
    rows.append({
        'case': case, 'duration_s': s['duration_s'], 'pass': s['pass'],
        'max_pos_err_m': s['max_pos_err_m'], 'final_pos_err_m': s['final_pos_err_m'],
        'max_att_deg': s['max_att_deg'], 'max_rotor_force_n': s['max_rotor_force_n'],
        'nmpc_solves': solves, 'nmpc_fail_solves': fail_solves,
        'nmpc_fail_pct': 100.0 * fail_solves / max(1, solves),
        'control_samples_500hz': len(logs),
        'rotor_channel_saturation_samples': int(np.sum([r['motor_saturation'] for r in logs])),
        'alloc_residual_max': s['alloc_residual_max'],
        'wall_time_s': s['wall_time_s'], 'label': s['label'],
    })
fields = list(rows[0].keys())
with (R / 'R2_STAGE4_G1_RESULTS.csv').open('w', newline='', encoding='utf-8') as f:
    w = csv.DictWriter(f, fieldnames=fields, quoting=csv.QUOTE_MINIMAL)
    w.writeheader(); w.writerows(rows)
print(json.dumps(rows, indent=2))
