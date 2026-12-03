"""Two-panel boundary figure over the 9-cell grid plus the 6 held-out cells.

Left : refusal distance vs measured approach speed, with the closure law drawn for the
       inscribed radius (0.2505 m, optimistic) and the half-diagonal (0.3094 m, sound).
Right: the radius evidence that decides between them - minimum centre distance reached
       in each run, split by touched / stopped clean.
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
TAU, ACC = 0.467, 2.85
R_INS, R_DIAG, R_TOUCH = 0.2505, 0.3094, 0.2846


def c(v):
    return TAU * v + v * v / (2 * ACC)


rows = []
for tag, path in [('grid', 'results/braking_boundary_20261120/score.json'),
                  ('heldout', 'results/braking_boundary_holdout_20261120/score.json')]:
    for r in json.loads((R / path).read_text(encoding='utf-8')):
        r['set'] = tag
        rows.append(r)

fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.2, 4.6), gridspec_kw=dict(width_ratios=[1.35, 1]))

v = np.linspace(.25, .9, 300)
ax.fill_between(v, R_INS + c(v), R_DIAG + c(v), color='#f2d9a0', alpha=.55, lw=0,
                label='candidate radius band 0.2505--0.3094 m')
for radius, style, lab in [(R_INS, '--', 'inscribed 0.2505 m'),
                           (R_TOUCH, '-', 'measured touching radius 0.285 m'),
                           (R_DIAG, '--', 'half-diagonal 0.3094 m')]:
    ax.plot(v, radius + c(v), style, color='.3' if radius != R_TOUCH else '#4a4a4a',
            lw=1.5 if radius == R_TOUCH else .9, label='$r+c(v)$: ' + lab)

for r in rows:
    x, y = r['actual_approach_speed_m_s'], r['actual_refusal_center_m']
    contact = r['full_contacts'] > 0
    mark = 'o' if r['set'] == 'grid' else 's'
    if contact:
        ax.plot(x, y, mark, ms=7.5 if mark == 'o' else 6, mfc='#b2182b', mec='#b2182b',
                zorder=4, label='_nolegend_')
    else:
        ax.plot(x, y, mark, ms=7.5 if mark == 'o' else 6, mfc='none',
                mec='#b2182b' if not r['passed'] else '#1b7837',
                mew=1.4, zorder=4, label='_nolegend_')

miss = next(r for r in rows if r['set'] == 'heldout' and r['case'] == 'v1.00_d0.78')
ax.annotate('held-out miss: 36 mm above the\nfitted threshold, still touches',
            (miss['actual_approach_speed_m_s'], miss['actual_refusal_center_m']),
            xytext=(-8, 20), textcoords='offset points', fontsize=6.4, color='.15', ha='right',
            arrowprops=dict(arrowstyle='-', lw=.7, color='.35'))
ax.set_xlabel('measured approach speed at refusal (m/s)', fontsize=7.6)
ax.set_ylabel('measured centre-to-box distance at refusal (m)', fontsize=7.6)
ax.set_xlim(.25, .92); ax.set_ylim(.33, 1.06)
ax.tick_params(labelsize=7)
handles, labels = ax.get_legend_handles_labels()
ax.set_title('15 cells (circles: 9-cell grid, squares: 6 held-out)\n'
             'filled red = contact, open green = certified, open red = clean but uncertified',
             fontsize=7.2, loc='left')
for s in ('top', 'right'):
    ax.spines[s].set_visible(False)

touched = [r['min_center_m'] for r in rows if r['full_contacts'] > 0]
clean = [r['min_center_m'] for r in rows if r['full_contacts'] == 0]
rng = np.random.default_rng(0)
bx.axhspan(0.2824, 0.2868, color='#f2d9a0', alpha=.8, lw=0)
bx.plot(rng.normal(.6, .05, len(touched)), touched, 'o', ms=6, mfc='#b2182b', mec='none', alpha=.85)
bx.plot(rng.normal(1.4, .05, len(clean)), clean, 'o', ms=6, mfc='#1b7837', mec='none', alpha=.85)
bx.axhline(R_INS, ls=':', color='.45', lw=.9); bx.axhline(R_DIAG, ls=':', color='.45', lw=.9)
bx.text(1.52, R_INS, 'inscribed 0.2505', fontsize=6.2, color='.35', va='center')
bx.text(1.52, R_DIAG, 'half-diagonal 0.3094', fontsize=6.2, color='.35', va='center')
bx.annotate('4 mm window\n0.282--0.287 m', (1.05, .2846), xytext=(1.12, .37), fontsize=6.4,
            color='.2', ha='center', arrowprops=dict(arrowstyle='-', lw=.7, color='.35'))
bx.set_xlim(.35, 2.1); bx.set_ylim(.22, .60)
bx.set_xticks([.6, 1.4]); bx.set_xticklabels([f'touched\n(n={len(touched)})', f'clean\n(n={len(clean)})'], fontsize=7)
bx.set_ylabel('minimum centre distance reached (m)', fontsize=7.6)
bx.tick_params(labelsize=7)
bx.set_title('no sphere fits: touching down to 0.282,\nclean stops only from 0.287 up', fontsize=7.2, loc='left')
for s in ('top', 'right'):
    bx.spines[s].set_visible(False)
fig.tight_layout(rect=[0, .12, 1, 1])
fig.legend(handles, labels, loc='lower center', ncol=2, fontsize=6.6, frameon=False,
           handlelength=1.9, columnspacing=1.8)
out = R / 'results/braking_boundary_holdout_20261120/tested_boundary_15cells.png'
fig.savefig(out, dpi=300)
print('wrote', out, len(rows), 'cells;', len(touched), 'touched,', len(clean), 'clean')
