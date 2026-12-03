"""Combine the 9-cell grid and the 6 held-out cells into one soundness check.

Three questions:
 1) does the law's stopping-travel term hold out of sample?
 2) what is the pure geometric contact radius (independent of any law)?
 3) if the gate uses that radius, how many contacts does it miss / how many clean stops does it refuse?
"""
import json
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
rows = []
for tag, path in [('grid', 'results/braking_boundary_20261120/score.json'),
                  ('heldout', 'results/braking_boundary_holdout_20261120/score.json')]:
    for r in json.loads((R / path).read_text(encoding='utf-8')):
        r['set'] = tag
        rows.append(r)

TAU, A = 0.467, 2.85
c = lambda v: TAU * v + v * v / (2 * A)
R_INS, R_DIAG = 0.2505, 0.3094

print('=== 1) travel residual, out of sample ===')
for r in rows:
    v = r['actual_approach_speed_m_s']
    travel = r['actual_refusal_center_m'] - r['min_center_m']
    res = travel - c(v)
    print(f"{r['set']:7s} {r['case']:12s} v={v:.3f} travel={travel:.4f} c(v)={c(v):.4f} "
          f"res={1e3*res:+.1f}mm min_c={r['min_center_m']:.4f} contact={r['full_contacts']>0}")

print('\n=== 2) geometric contact radius, law-free ===')
cl_min = [r['min_center_m'] for r in rows if r['full_contacts'] > 0]
cl_max = [r['min_center_m'] for r in rows if r['full_contacts'] == 0]
print('touched: min center in [{:.4f}, {:.4f}]  n={}'.format(min(cl_min), max(cl_min), len(cl_min)))
print('clean  : min center in [{:.4f}, {:.4f}]  n={}'.format(min(cl_max), max(cl_max), len(cl_max)))
lo, hi = max(cl_min), min(cl_max)
print(f'radius window implied by observations: [{lo:.4f}, {hi:.4f}]  width={1e3*(hi-lo):.1f} mm')

print('\n=== 3) soundness of d >= r + c(v) for two radius choices ===')
for name, radius in [('inscribed 0.2505', R_INS), ('half-diagonal 0.3094', R_DIAG)]:
    miss = over = hit = 0
    for r in rows:
        v = r['actual_approach_speed_m_s']
        thr = radius + c(v)
        pred = r['actual_refusal_center_m'] < thr
        act = r['full_contacts'] > 0
        if pred == act:
            hit += 1
        elif act:
            miss += 1
        else:
            over += 1
            print(f'   over-refusal {r["case"]:12s} d={r["actual_refusal_center_m"]:.4f} thr={thr:.4f}')
    print(f'   {name}: hit={hit} missed-contact={miss} over-refusal={over} of {len(rows)}')

print('\n=== 4) does the r+law form separate all cells for some single r? ===')
intervals = []
for r in rows:
    v = r['actual_approach_speed_m_s']
    base = r['actual_refusal_center_m'] - c(v)
    intervals.append((base, r['full_contacts'] > 0, r['case']))
need_gt = max([b for b, t, _ in intervals if t])   # r must exceed this to call every contact a contact
need_lt = min([b for b, t, _ in intervals if not t])  # and stay below this to keep clean stops clean
print(f'r must lie in ({need_gt:.4f}, {need_lt:.4f})  width={1e3*(need_lt-need_gt):.1f} mm; '
      f'usable={need_gt < need_lt}')
