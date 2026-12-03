"""Closure fit: centre travel from refusal to rest, as a function of the measured approach speed."""
import json
from pathlib import Path
import numpy as np

p = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\braking_boundary_20261120\score.json')
rows = json.loads(p.read_text(encoding='utf-8'))
print('cell         v_appr   refusal   min_c   travel  gap  contacts')
use = []
for r in rows:
    travel = r['actual_refusal_center_m'] - r['min_center_m']
    gap = r['min_center_m'] - 0.2505
    free = r['full_contacts'] == 0
    print(f"{r['case']:12s} {r['actual_approach_speed_m_s']:.3f}  {r['actual_refusal_center_m']:.3f}  "
          f"{r['min_center_m']:.3f}  {travel:.3f}  {gap:+.3f}  {r['full_contacts']:3d}"
          + ('' if free else '   (contact-limited)'))
    if free and r['min_center_m'] > 0.3:
        use.append((r['actual_approach_speed_m_s'], travel))

print('\nfree-run points used for the fit:', use)
v = np.array([u[0] for u in use])
c = np.array([u[1] for u in use])
A = np.stack([v, v * v / (2.)], 1)          # c = tau*v + v^2/(2a)
(tau, inv_a), res, *_ = np.linalg.lstsq(A, c, rcond=None)
a = 1. / inv_a
print('fitted latency tau = %.3f s, deceleration a = %.2f m/s^2' % (tau, a))
for vi, ci in use:
    pred = tau * vi + vi * vi / (2 * a)
    print('  v=%.3f measured=%.3f predicted=%.3f err=%+.4f' % (vi, ci, pred, ci - pred))
