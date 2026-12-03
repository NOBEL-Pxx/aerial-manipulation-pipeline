"""Build the r36 mechanism figure: 2x2 decision, flights, temporal anchor."""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'r3_collision_inject_20261115'
CP = ROOT / 'results/policy_matrix_r36/centre/visible_centre_partial_w15_r36'
EP = ROOT / 'results/policy_matrix_r36/exact/visible_exact_partial_w15_r36'
ES = ROOT / 'results/exact_branch_r35/visible_exact_la04_w15_r35'
ACC = json.loads((ROOT / 'results/temporal_alignment_r36/summary.json').read_text())
REF = np.asarray(ACC['refusal']['position'], float)

plt.rcParams.update({
    'font.family': 'DejaVu Serif',
    'font.size': 6.6,
    'axes.linewidth': .65,
    'xtick.major.width': .55,
    'ytick.major.width': .55,
})
fig = plt.figure(figsize=(7.0, 2.7))
gs = fig.add_gridspec(1, 3, width_ratios=[1.25, 1.0, 1.0], wspace=.28)


def first_and_tail(case):
    pos = np.load(case / 'flight.npy').astype(float)
    i = int(np.argmin(np.linalg.norm(pos - REF, axis=1)))
    return pos[i:]


# (a) 2x2 ---------------------------------------------------------------
ax = fig.add_subplot(gs[0])
ax.set_xlim(-.52, 2.04)
ax.set_ylim(-.22, 2.34)
ax.axis('off')
ax.set_title('(a) Same state, two factors', loc='left', fontsize=7.2, pad=14)
cols = ['partial\nevidence\n(unknown admitted)', 'strict\nknown-free\n(unknown vetoes)']
rows = ['$3\\times3\\times3$\ncentre block', 'exact\ncapsule--AABB']
for x, c in enumerate(cols):
    ax.text(x + .5, 1.99, c, ha='center', va='bottom', fontsize=4.9, linespacing=1.05)
for y, r in enumerate(rows):
    ax.text(-.06, 1.5 - y, r, ha='right', va='center', fontsize=5.5, linespacing=1.1)
cells = [
    (0, 1, 'CLEAR\n24.1 m flown\n900/900 covered', '#dceaf6'),
    (1, 1, 'UNKNOWN\n0 m\n0/900 covered', '#f6ded9'),
    (0, 0, 'CLEAR\n24.5 m flown\n900/900 covered', '#dceaf6'),
    (1, 0, 'UNKNOWN\n0 m\n0/900 covered', '#f6ded9'),
]
for x, y, text, color in cells:
    patch = FancyBboxPatch((x + .025, y + .03), .95, .94,
                           boxstyle='round,pad=.01,rounding_size=.04',
                           linewidth=.55, edgecolor='#888888', facecolor=color)
    ax.add_patch(patch)
    ax.text(x + .5, y + .5, text, ha='center', va='center', fontsize=5.7, linespacing=1.18)
ax.text(1.0, -.05, 'geometry: no verdict change\npolicy: stops the flight\n1,049 clear: $3\\times3\\times3$ 82 / exact 885',
        ha='center', va='top', fontsize=4.6, color='#333333', linespacing=1.15, clip_on=False)


# (b) flights -----------------------------------------------------------
ax = fig.add_subplot(gs[1])
cp = first_and_tail(CP)
ep = first_and_tail(EP)
ax.plot(cp[:, 0], cp[:, 1], color='#b03a2e', lw=1.15, label='$3\\times3\\times3$ / partial')
ax.plot(ep[:, 0], ep[:, 1], color='#2a5d9f', lw=1.15, label='exact / partial')
ax.plot([0], [0], 'o', ms=3.2, color='#111111', zorder=4)
ax.text(-4.7, -2.6, 'strict arms\nstop at origin', fontsize=4.9, color='#111111', linespacing=1.0)
ax.text(4.15, -2.4, '$3\\times3\\times3$ 24.1 m', fontsize=5.3, color='#b03a2e')
ax.text(4.15, -4.3, 'exact 24.5 m', fontsize=5.3, color='#2a5d9f')
ax.set_xlabel('$x$ (m)', fontsize=6.2, labelpad=1)
ax.set_ylabel('$y$ (m)', fontsize=6.2, labelpad=1)
ax.set_title('(b) Horizontal flight', loc='left', fontsize=7.2, pad=5)
ax.set_aspect('equal', adjustable='datalim')
ax.tick_params(labelsize=5.4, length=1.8, pad=1.5)
ax.legend(loc='lower left', fontsize=5.0, frameon=False, handlelength=1.2,
          borderpad=.1, labelspacing=.2)
ax.grid(True, lw=.22, color='#dddddd')

# (c) temporal anchor ---------------------------------------------------
ax = fig.add_subplot(gs[2])
s = np.linspace(0, .208848, 200)
z0 = REF[2]
ax.plot(s, z0 + s, color='#b03a2e', lw=1.15)
ax.plot(s, z0 + .156022 + s, color='#2a5d9f', lw=1.15)
pos = np.load(ES / 'flight.npy').astype(float)
i = int(np.argmin(np.linalg.norm(pos - REF, axis=1)))
tail = pos[i:i + 40]
ds = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tail, axis=0), axis=1))]
ax.plot(ds, tail[:, 2], color='#3b3b3b', lw=1.35)
future_z = ACC['check_B_lookahead']['actual_future_pose'][2]
q_z = z0 + .156022
ax.plot([0], [q_z], 'o', ms=3.0, color='#2a5d9f', zorder=5)
ax.plot([0], [future_z], 's', ms=3.0, color='#3b3b3b', zorder=5)
ax.annotate('', xy=(.0015, q_z), xytext=(.0015, future_z),
            arrowprops=dict(arrowstyle='<->', lw=.55, color='#555555'))
ax.text(.006, (q_z + future_z) / 2, '0.101 m', fontsize=5.0,
        va='center', ha='left', color='#333333')


ax.text(.125, 8.245, '0.4 s lookahead', fontsize=5.0, color='#2a5d9f')
ax.text(.150, 8.050, 'immediate query', fontsize=5.0, color='#b03a2e')
ax.text(.045, 7.936, 'executed stop', fontsize=5.0, color='#3b3b3b')
ax.set_xlabel('distance along stop line (m)', fontsize=6.2, labelpad=1)
ax.set_ylabel('$z$ (m)', fontsize=6.2, labelpad=1)
ax.set_title('(c) Temporal anchor', loc='left', fontsize=7.2, pad=5)
ax.tick_params(labelsize=5.4, length=1.8, pad=1.5)
ax.grid(True, lw=.22, color='#dddddd')
ax.set_xlim(-.006, .222)
ax.set_ylim(7.925, 8.315)

fig.savefig(OUT / 'fig11_gate_decomposition.pdf', bbox_inches='tight', pad_inches=.02)
fig.savefig(OUT / '_fig11_preview.png', dpi=300, bbox_inches='tight', pad_inches=.02)
print('wrote', OUT / 'fig11_gate_decomposition.pdf')



