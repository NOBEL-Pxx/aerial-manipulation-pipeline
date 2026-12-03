"""Round 14: refusal-to-halt dynamics of the counterfactual run (point-to-AABB)."""
import numpy as np
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_ablate_20261119\unseen_guarded_ablate')
fl = np.load(ROOT / 'flight.npy')
BOX = np.array([7.529372469169174, -26.968663964602037, 8.0])
HALF = np.array([2.5, 2.5, 4.0])
LO, HI = BOX - HALF, BOX + HALF

d = np.maximum(np.maximum(LO - fl[:, :3], fl[:, :3] - HI), 0)
gap = np.linalg.norm(d, axis=1)
sp = np.linalg.norm(np.diff(fl[:, :3], axis=0), axis=1) * 60.
i0, i1 = 3306, 3485
print('gap at refusal %.3f, at halt %.3f, drift %.3f m' % (gap[i0], gap[i1], gap[i0] - gap[i1]))
print('speed at refusal %.3f, at halt %.3f, mean during %.3f, max during %.3f'
      % (sp[i0], sp[min(i1, len(sp) - 1)], sp[i0:min(i1, len(sp))].mean(), sp[i0:min(i1, len(sp))].max()))
print('duration %.2f s, min gap %.4f at %d' % ((i1 - i0) / 60., gap.min(), int(gap.argmin())))
for k in range(0, 181, 30):
    j = min(i0 + k, len(sp) - 1)
    print('  t=%4.1f s  speed %.3f  gap %.3f' % (k / 60., sp[j], gap[j]))
