"""Find the queries where the audit says undecidable and v3 says clear, and show why."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
sys.path.insert(0, str(ROOT))
import audit_supercover_gap as A          # noqa: E402
from guarded_inspection_v3 import _lattice_cells, guarded_motion_evidence   # noqa: E402

run = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
checks, _, _, _ = A.replay(run)
seg = {r['segment']: r['target'] for r in A.ev_query_targets(run)}
rows = json.loads((ROOT / 'results/supercover_audit_20261120'
                   / 'guarded_fallback_gui_v2_20261119_unseen_guarded.json').read_text(encoding='utf-8'))

shown = 0
stat = {'audit_undec_v3_clear': 0, 'both_same': 0}
for (q, occ, free), ref in zip(checks, rows):
    pos = np.asarray(q['position'], float)
    tgt = np.asarray(q.get('target', seg[q['segment']]), float)
    vel = np.asarray(q['velocity'], float)
    g = guarded_motion_evidence(pos, tgt, vel, occ, free)
    if ref['supercover'] == 'clear' and g['verdict'] == 'clear':
        stat['both_same'] += 1
        continue
    if ref['supercover'] == 'undecidable' and g['verdict'] == 'clear':
        stat['audit_undec_v3_clear'] += 1
        if shown < 2:
            horizon = float(q['horizon_m'])
            delta = tgt - pos
            end = pos + delta * (horizon / max(float(np.linalg.norm(delta)), 1e-9))
            ca = A.supercover(pos, end)
            cb = _lattice_cells(pos, end, A.CELL)
            print(f"seq {q['sequence']} horizon_rec {horizon:.4f} horizon_v3 {g['horizon_m']:.4f} "
                  f"speed {np.linalg.norm(vel):.4f}")
            print(f"  audit cor n={len(ca)} unk={len(ca - occ - free)}  v3 cor n={len(cb)} unk={len(cb - occ - free)}")
            print('  audit unknown cells:', sorted(ca - occ - free)[:4])
            print('  v3 unknown cells   :', sorted(cb - occ - free)[:4])
            only_a = ca - cb
            print('  audit-only cells:', sorted(only_a)[:4], 'n', len(only_a),
                  'unknown among them:', sum(1 for c in only_a if c not in occ and c not in free))
            shown += 1
print(stat)
