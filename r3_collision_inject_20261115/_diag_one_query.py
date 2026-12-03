"""Print the raw traversal for one disagreeing query (seq 795)."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
sys.path.insert(0, str(ROOT))
import audit_supercover_gap as A
from guarded_inspection_v3 import _lattice_cells

run = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
checks, _, _, _ = A.replay(run)
seg = {r['segment']: r['target'] for r in A.ev_query_targets(run)}
q = next(c[0] for c in checks if c[0]['sequence'] == 795)
pos = np.asarray(q['position'], float)
tgt = np.asarray(q.get('target', seg[q['segment']]), float)
horizon = float(q['horizon_m'])
delta = tgt - pos
end = pos + delta * (horizon / max(float(np.linalg.norm(delta)), 1e-9))
print('pos', pos, 'tgt', tgt, 'end', end, 'horizon', horizon)
print('a = pos/CELL', pos / A.CELL)
print('b = end/CELL', end / A.CELL)
print('i audit', np.floor(pos / A.CELL + .5).astype(int))
print('audit cells', sorted(A.supercover(pos, end)))
print('v3    cells', sorted(_lattice_cells(pos, end, A.CELL)))
print('key(pos)', A.key(pos))
