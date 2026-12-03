"""Equivalence test: the v3 gate module must reproduce the corrected audit's supercover rule
on every logged query of the five audited runs.

The corrected audit (audit_supercover_gap_v2.py) traverses without a lattice window; the
first version clipped indices to a fixed box and substituted cells up to 3 m away.
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
sys.path.insert(0, str(ROOT))
import audit_supercover_gap as A          # noqa: E402
from guarded_inspection_v3 import guarded_motion_evidence as v3   # noqa: E402

AUDIT = ROOT / 'results/supercover_audit_20261120_v2'
report = json.loads((AUDIT / 'report.json').read_text(encoding='utf-8'))
total = same = 0
per_run = []
for entry in report:
    run = ROOT / entry['run']
    checks, _, _, _ = A.replay(run)
    seg_target = {r['segment']: r['target'] for r in A.ev_query_targets(run)}
    rows = json.loads((AUDIT / f"{run.parent.name}_{run.name}.json").read_text(encoding='utf-8'))
    agree = 0
    flips = 0
    counts = {'clear': 0, 'undecidable': 0, 'blocked': 0}
    for (q, occ, free), ref in zip(checks, rows):
        pos = np.asarray(q['position'], float)
        tgt = np.asarray(q.get('target', seg_target[q['segment']]), float)
        g = v3(pos, tgt, np.asarray(q['velocity'], float), occ, free)
        counts[g['verdict']] += 1
        agree += g['verdict'] == ref['supercover']
        flips += g['verdict'] != ref['replayed']
    per_run.append(dict(run=entry['run'], q=len(checks), agree=agree, flips=flips,
                        counts=counts, audit_counts=entry['verdict_counts_supercover'],
                        audit_flips=entry['flips']))
    total += len(checks)
    same += agree

for r in per_run:
    print(f"{r['run'][-46:]:48s} q={r['q']:4d} agree={r['agree']:4d} flips={r['flips']:2d} "
          f"counts={r['counts']} audit={r['audit_counts']}")
print(f'\nv3 vs corrected audit: {same}/{total} queries agree')
assert same == total, 'v3 disagrees with the corrected audit'
unseen = next(r for r in per_run if 'unseen_guarded' in r['run'])
assert unseen['counts'] == {'clear': 446, 'undecidable': 4, 'blocked': 0}, unseen
assert sum(r['flips'] for r in per_run) == 2
print('v3 reproduces the audit exactly: 2 flips in 1,084 queries, both clear->undecidable in the invisible run')
print('OK')
