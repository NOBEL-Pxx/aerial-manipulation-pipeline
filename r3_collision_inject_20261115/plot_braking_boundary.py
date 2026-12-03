"""Boundary figure: refusal distance vs measured approach speed, with the fitted closure law."""
import json
from pathlib import Path
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
score = json.loads((R / 'results/braking_boundary_20261120/score.json').read_text(encoding='utf-8'))
BODY = 0.2505
TAU, ACC = 0.467, 2.85

rows = sorted(score, key=lambda r: (r['actual_approach_speed_m_s'], r['threshold_center_m']))
fig, ax = plt.subplots(figsize=(6.4, 4.2))

v = np.linspace(.25, .9, 200)
ax.plot(v, BODY + TAU * v + v * v / (2 * ACC), '--', color='.35', lw=1.1)
ax.fill_between(v, 0, BODY + TAU * v + v * v / (2 * ACC), color='.88', alpha=.6, lw=0)
xc = .60
ax.text(xc, BODY + TAU * xc + xc * xc / (2 * ACC) + .035,
        'fitted closure  $r_{\\rm body}+0.47v+v^2/5.7$', fontsize=6.5, color='.32')

for r in rows:
    x = r['actual_approach_speed_m_s']
    y = r['threshold_center_m']
    ok = r['passed']
    no_contact = r['full_contacts'] == 0
    if ok:
        ax.plot(x, y, 'o', ms=9, mfc='#1b7837', mec='#1b7837', zorder=4)
    elif no_contact:
        ax.plot(x, y, 'o', ms=9, mfc='none', mec='#b2182b', mew=1.6, zorder=4)
    else:
        ax.plot(x, y, 'x', ms=9, color='#b2182b', mew=1.6, zorder=4)

ann = {'v0.35_d0.40': ('69 contact frames', 8, -16, 'left'),
       'v0.70_d0.40': ('51', -10, -14, 'right'),
       'v1.00_d0.40': ('50', 10, -14, 'left'),
       'v1.00_d0.70': ('7', 10, -10, 'left'),
       'v0.70_d0.70': ('gap 61 mm', 10, 6, 'left'),
       'v0.35_d0.70': ('gap 261 mm', 10, 6, 'left'),
       'v1.00_d1.00': ('stopped, not certified:\n25 mm/s, 56 mm off anchor', 12, -26, 'left')}
for r in rows:
    lab = ann.get(r['case'])
    if lab:
        ax.annotate(lab[0], (r['actual_approach_speed_m_s'], r['threshold_center_m']),
                    textcoords='offset points', xytext=(lab[1], lab[2]), fontsize=6.2,
                    color='.25', ha=lab[3])

ax.set_xlabel('measured approach speed at refusal (m/s)', fontsize=8)
ax.set_ylabel('measured centre-to-box distance at refusal (m)', fontsize=8)
ax.set_xlim(.25, .92); ax.set_ylim(.33, 1.06)
ax.tick_params(labelsize=7.5)
ax.set_title('Nine pre-registered cells: filled = certified stop, cross = contact,\n'
             'open = stopped without contact but outside the certification margin',
             fontsize=7.8, loc='left')
for s in ('top', 'right'):
    ax.spines[s].set_visible(False)
fig.tight_layout()
out = R / 'results/braking_boundary_20261120/tested_boundary_closure.png'
fig.savefig(out, dpi=300)
print('wrote', out, len(rows), 'cells')



