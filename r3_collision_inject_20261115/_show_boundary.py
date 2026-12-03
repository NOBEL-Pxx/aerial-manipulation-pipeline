import json
from pathlib import Path

p = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\braking_boundary_20261120\score.json')
d = json.loads(p.read_text(encoding='utf-8'))
print('rows', len(d))
hdr = ('case', 'v', 'd', 'actual_d', 'appr', 'task_c', 'full_c', 'min_c', 'anchor', 'v_end', 'drift', 'pass')
print('{:13s}{:>5s}{:>6s}{:>9s}{:>7s}{:>8s}{:>7s}{:>8s}{:>8s}{:>9s}{:>7s}{:>6s}'.format(*hdr))
for r in sorted(d, key=lambda x: (-x['reference_speed_m_s'], -x['threshold_center_m'])):
    print('{:13s}{:5.2f}{:6.2f}{:9.3f}{:7.3f}{:8d}{:7d}{:8.3f}{:8.3f}{:9.4f}{:7.3f}{:>6s}'.format(
        r['case'], r['reference_speed_m_s'], r['threshold_center_m'], r['actual_refusal_center_m'],
        r['actual_approach_speed_m_s'], r['task_contacts'], r['full_contacts'], r['min_center_m'],
        r['final_anchor_error_m'], r['final_speed_m_s'], r['anchor_drift_m'], str(r['passed'])))
print()
print('exit/summary per case:')
for case in sorted({r['case'] for r in d}):
    d2 = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\braking_boundary_20261120') / case
    ex = json.loads((d2 / 'exit.json').read_text(encoding='utf-8'))
    sm = json.loads((d2 / 'summary.json').read_text(encoding='utf-8'))
    print(case, 'exit', ex, 'result', sm.get('result'), 'reason', sm.get('reason'))
