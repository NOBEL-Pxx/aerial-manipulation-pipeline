"""Align the live v3 run and the recorded v2 run by (segment, sample), then diff verdicts.

Sequence numbers shift between runs (map_delta ordering), so they cannot be used as a key.
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
sys.path.insert(0, str(ROOT))
import audit_supercover_gap as A
from guarded_inspection_v3 import guarded_motion_evidence as v3

NEW = ROOT / 'results/v3_gate_closed_loop_20261120/unseen_v3'
OLD = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'


def load(path):
    out = []
    with path.open(encoding='utf-8') as fh:
        for line in fh:
            r = json.loads(line.strip() or '{}')
            if r.get('kind') in ('guarded_query', 'guarded_recheck'):
                out.append(r)
    return out


live, rec = load(NEW / 'evidence.jsonl'), load(OLD / 'evidence.jsonl')
print('records live/recorded', len(live), len(rec), '| kinds live',
      {k: sum(1 for r in live if r['kind'] == k) for k in ('guarded_query', 'guarded_recheck')})
k_live = {(r['segment'], r['sample']): r for r in live}
k_rec = {(r['segment'], r['sample']): r for r in rec}
print('key overlap', len(set(k_live) & set(k_rec)), 'live-only', len(set(k_live) - set(k_rec)),
      'rec-only', len(set(k_rec) - set(k_live)))

diffs = []
for key in sorted(set(k_live) & set(k_rec)):
    a, b = k_rec[key], k_live[key]
    if a['verdict'] != b['verdict']:
        diffs.append((key, a, b))
print('verdict diffs:', len(diffs))
for key, a, b in diffs:
    print(f'  sample {key[1]:5d} seg {key[0]:3d}: recorded {a["verdict"]:11s} (cor {a["corridor_total"]} '
          f'unk {a["corridor_unknown"]})  ->  live {b["verdict"]:11s} (cor {b["corridor_total"]} '
          f'unk {b["corridor_unknown"]} extra {b.get("corridor_extra_cells")})')
print('live verdicts', {v: sum(1 for r in live if r['verdict'] == v) for v in ('clear', 'undecidable', 'blocked')})
print('recorded verdicts', {v: sum(1 for r in rec if r['verdict'] == v) for v in ('clear', 'undecidable', 'blocked')})

# offline reference on the replayed map, keyed by (segment, sample) too
checks, _, _, _ = A.replay(OLD)
seg_target = {r['segment']: r['target'] for r in A.ev_query_targets(OLD)}
off = []
for (q, occ, free) in checks:
    pos = np.asarray(q['position'], float)
    tgt = np.asarray(q.get('target', seg_target[q['segment']]), float)
    g = v3(pos, tgt, np.asarray(q['velocity'], float), occ, free)
    key = (q['segment'], q['sample'])
    off.append((key, g['verdict'], g['corridor_unknown'], g['corridor_extra_cells']))
k_off = {r[0]: r for r in off}
print('offline verdicts', {v: sum(1 for r in off if r[1] == v) for v in ('clear', 'undecidable', 'blocked')})
print('offline vs live mismatch count:',
      sum(1 for k, _, v, _ in [(k, *k_off[k][1:]) for k in set(k_off) & set(k_live)]
          if False) if False else None)
mism = [(k, k_off[k][1], k_live[k]['verdict']) for k in set(k_off) & set(k_live) if k_off[k][1] != k_live[k]['verdict']]
print('offline-v3 vs live-v3 mismatches:', len(mism))
for k, o, l in sorted(mism, key=lambda z: z[0][1]):
    print(f'  sample {k[1]:5d}: offline {o:11s} (unk {k_off[k][2]} extra {k_off[k][3]})  live {l}')
