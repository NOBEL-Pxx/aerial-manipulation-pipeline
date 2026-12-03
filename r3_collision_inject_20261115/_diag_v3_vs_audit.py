"""Diagnose why v3 and the audit's supercover disagree on the invisible-box run."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
sys.path.insert(0, str(ROOT))
import audit_supercover_gap as A          # noqa: E402
from guarded_inspection_v3 import _lattice_cells   # noqa: E402

run = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
checks, _, _, _ = A.replay(run)
seg = {}
for r in A.ev_query_targets(run):
    seg[r['segment']] = r['target']
rows = json.loads((ROOT / 'results/supercover_audit_20261120'
                   / 'guarded_fallback_gui_v2_20261119_unseen_guarded.json').read_text(encoding='utf-8'))

shown = 0
for (q, occ, free), ref in zip(checks, rows):
    pos = np.asarray(q['position'], float)
    tgt = np.asarray(q.get('target', seg[q['segment']]), float)
    horizon = float(q['horizon_m'])
    delta = tgt - pos
    end = pos + delta * (horizon / max(float(np.linalg.norm(delta)), 1e-9))
    ca = A.supercover(pos, end)
    cb = _lattice_cells(pos, end, A.CELL)
    if ca == cb:
        continue
    print(f"seq {q['sequence']} pos {np.round(pos,3)} end {np.round(end,3)} horizon {horizon:.3f}")
    print(f'  audit n={len(ca)}  v3 n={len(cb)}')
    only_a = ca - cb
    only_b = cb - ca
    print('  only audit:', sorted(only_a)[:6], '... n', len(only_a))
    print('  only v3   :', sorted(only_b)[:6], '... n', len(only_b))
    for c in sorted(only_a)[:4]:
        print('   cell', c, 'in free', c in free, 'in occ', c in occ)
    shown += 1
    if shown >= 3:
        break
print('checked', len(checks), 'queries')
