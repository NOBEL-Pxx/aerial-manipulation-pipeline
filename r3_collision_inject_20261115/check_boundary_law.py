"""Assert that the fitted closure law separates all nine cells, and print the threshold triple."""
import json
from pathlib import Path
import numpy as np

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
rows = json.loads((R / 'results/braking_boundary_20261120/score.json').read_text(encoding='utf-8'))
BODY, TAU, ACC = 0.2505, 0.467, 2.85
viol = 0
for r in rows:
    v = r['actual_approach_speed_m_s']
    c = TAU * v + v * v / (2 * ACC)
    thr = BODY + c
    cao = r['full_contacts'] > 0
    pred = r['actual_refusal_center_m'] < thr
    if pred != cao:
        viol += 1
        print('VIOLATION', r['case'], 'thr', round(thr, 3), 'actual', round(r['actual_refusal_center_m'], 3),
              'contacts', r['full_contacts'])
    print(f"{r['case']:12s} v={v:.3f} d_refuse={r['actual_refusal_center_m']:.3f} "
          f"r+c={thr:.3f} pred/actual contact {pred}/{cao}")
print('violations', viol, 'of', len(rows))
for v in (0.337, 0.674, 0.798):
    print('v', v, 'r+c(fitted)', round(BODY + TAU * v + v * v / (2 * ACC), 3))
print('measured travel triple', [round(r['actual_refusal_center_m'] - r['min_center_m'], 3)
                                 for r in rows if r['case'] in ('v0.35_d1.00', 'v0.70_d1.00', 'v1.00_d1.00')])
