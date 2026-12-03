"""Build the r38 evidence-chain figure: five checks, five objects."""
from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

OUT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115')

plt.rcParams.update({
    'font.family': 'DejaVu Serif',
    'font.size': 6.6,
})

fig = plt.figure(figsize=(7.0, 2.35))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 1)
ax.set_ylim(0, 1)
ax.axis('off')

boxes = [
    ('1  Authorization', '532 / 1,049 refused\n$h\\leq0.883$ m', '#e8eef5', '#2a5d9f'),
    ('2  Stop query', '164 / 1,049 refused\n369 stop-clear,\nhorizon-refused', '#e8eef5', '#2a5d9f'),
    ('3  Geometry branch', 'same state, one factor\n0.720 m  vs  24.525 m', '#f7eee5', '#a0522d'),
    ('4  Executed prefix', '158 / 3,001 frames\nuncovered; 13 after CLEAR', '#f7eee5', '#a0522d'),
    ('5  Fallback', 'Def. 2 pass\n899 / 900 uncovered\n0 certified', '#f3e6e5', '#8b2e2e'),
]
w, gap = 0.168, 0.027
x0 = 0.02
y0, h = 0.30, 0.47
for i, (title, body, face, edge) in enumerate(boxes):
    x = x0 + i * (w + gap)
    patch = FancyBboxPatch((x, y0), w, h,
                           boxstyle='round,pad=0.004,rounding_size=0.012',
                           linewidth=0.6, edgecolor=edge, facecolor=face)
    ax.add_patch(patch)
    ax.text(x + w / 2, y0 + h - 0.062, title, ha='center', va='center',
            fontsize=7.0, color=edge, fontweight='bold')
    ax.text(x + w / 2, y0 + h / 2 - 0.02, body, ha='center', va='center',
            fontsize=6.2, linespacing=1.18, color='#222222')

# arrows
for i in range(4):
    xa = x0 + i * (w + gap) + w + 0.003
    xb = xa + gap - 0.006
    arr = FancyArrowPatch((xa, y0 + h / 2), (xb, y0 + h / 2),
                          arrowstyle='-|>', mutation_scale=7,
                          linewidth=0.55, color='#666666')
    ax.add_patch(arr)

# population brackets
ax.plot([x0, x0 + 2 * w + gap], [0.855, 0.855], color='#2a5d9f', lw=0.6)
ax.plot([x0 + 3 * (w + gap), x0 + 5 * w + 4 * gap], [0.855, 0.855], color='#a0522d', lw=0.6)
ax.text(x0 + (2 * w + gap) / 2, 0.875, 'historical queries (1,049)', ha='center',
        va='bottom', fontsize=6.2, color='#2a5d9f')
ax.text(x0 + 3 * (w + gap) + (2 * w + gap) / 2, 0.875,
        'executed branch + future state', ha='center', va='bottom',
        fontsize=6.2, color='#a0522d')

ax.text(0.5, 0.10, 'Each arrow changes the object being certified; no row is a continuation of the previous count.',
        ha='center', va='center', fontsize=6.0, color='#333333')
ax.text(0.5, 0.035, 'verdict  $\\neq$  permit  $\\neq$  certificate interval  $\\neq$  $\\mathsf{CertifiedStop}$',
        ha='center', va='center', fontsize=6.4, color='#111111')

fig.savefig(OUT / 'fig12_evidence_chain.pdf', bbox_inches='tight', pad_inches=0.02)
fig.savefig(OUT / '_fig12_preview.png', dpi=300, bbox_inches='tight', pad_inches=0.02)
print('wrote', OUT / 'fig12_evidence_chain.pdf')
