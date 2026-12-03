"""Figure (corrected): sampled corridor vs voxel-traversal corridor on recorded guarded runs.

Reads the window-free audit in results/supercover_audit_20261120_v2.
"""
import json
from pathlib import Path
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
rep = json.loads((R / 'results/supercover_audit_20261120_v2/report.json').read_text(encoding='utf-8'))

SHORT = {'unseen_guarded': 'unseen\n(450 q)', 'visible_guarded': 'visible\n(130 q)',
         'unseen_guarded_ablate': 'ablate\n(133 q)', 'v0.35_d1.00': 'brake d=1.00\n(184 q)',
         'v0.35_d0.70': 'brake d=0.70\n(187 q)'}
labels = [SHORT[r['run'].split('/')[-1]] for r in rep]
clip = np.array([r['queries_with_extra_cells'] for r in rep])
flip = np.array([r['flips'] for r in rep])

fig, axes = plt.subplots(1, 2, figsize=(9.2, 3.4), gridspec_kw={'width_ratios': [1.45, 1]})
ax = axes[0]
x = np.arange(len(rep))
ax.bar(x, clip, .62, color='.72', label='segment visits a cell\nthe sampler missed')
ax.bar(x, flip, .62, color='#b2182b', label='that cell is unlabelled\n(verdict would change)')
for i, (c, f) in enumerate(zip(clip, flip)):
    ax.text(i, max(c, f) + 1, f'{f}/{c}' if c else '0/0', ha='center', va='bottom', fontsize=7.5)
ax.set_xticks(x); ax.set_xticklabels(labels, fontsize=7.5)
ax.set_ylabel('guarded queries', fontsize=8)
ax.set_ylim(0, max(clip) * 1.22)
ax.tick_params(labelsize=7.5)
ax.legend(fontsize=6.6, loc='upper right', frameon=False)
ax.set_title('(a) corridor cells outside the 0.2 m sample set', fontsize=8.5, loc='left')

ax = axes[1]
u = next(r for r in rep if r['run'].endswith('unseen_guarded') and 'ablate' not in r['run'])
n = u['checks']
sm = u['verdict_counts_replayed']; sc = u['verdict_counts_supercover']
ax.barh([1.0], [sm['clear']], .5, color='#b2182b', label='clear')
ax.barh([1.0], [sm['undecidable']], .5, left=sm['clear'], color='.78', label='undecidable')
ax.barh([0.0], [sc['clear']], .5, color='#b2182b')
ax.barh([0.0], [sc['undecidable']], .5, left=sc['clear'], color='.78')
ax.text(sm['clear'] / 2, 1.25, f"clear {sm['clear']}", ha='center', fontsize=7)
ax.text(n - 2, 1.25, f"undec. {sm['undecidable']}", ha='right', fontsize=7)
ax.text(sc['clear'] / 2, -.25, f"clear {sc['clear']}", ha='center', fontsize=7)
ax.text(sc['clear'] + sc['undecidable'] / 2, -.25, f"undec. {sc['undecidable']}", ha='center', fontsize=7)
ax.set_yticks([1, 0]); ax.set_yticklabels(['0.2 m sampling\n(as run)', 'voxel traversal'], fontsize=7.5)
ax.set_xlim(0, n); ax.set_xlabel('queries (unseen, sparse map)', fontsize=8)
ax.set_ylim(-.7, 1.7); ax.tick_params(labelsize=7.5)
ax.spines['top'].set_visible(False); ax.spines['right'].set_visible(False)
ax.set_title('(b) verdict changes on the sparse-map run', fontsize=8.5, loc='left')

fig.text(.01, .01,
         'replay reproduces 1,083 of 1,084 recorded verdicts; 65 of 1,084 segments visit one extra corner cell, '
         '2 of them unlabelled; body envelope (+-0.55 m) covers every cell within 0.433 m of all 1,084 segments (0 missing)',
         fontsize=6.3, color='.35')
fig.tight_layout(rect=[0, .04, 1, 1])
out = R / 'results/supercover_audit_20261120_v2/fig_supercover_gap_v2.png'
fig.savefig(out, dpi=300)
print('wrote', out)
