"""Compare the v3 closed-loop run against the recorded v2 run, from the evidence streams."""
import json
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
NEW = ROOT / 'results/v3_gate_closed_loop_20261120/unseen_v3'
OLD = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'


def load(path):
    kinds = Counter()
    queries = []
    with path.open(encoding='utf-8') as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            r = json.loads(line)
            kinds[r.get('kind')] += 1
            if r.get('kind') in ('guarded_query', 'guarded_recheck'):
                queries.append(r)
    return kinds, queries


for tag, run in (('v2 recorded', OLD), ('v3 closed loop', NEW)):
    kinds, queries = load(run / 'evidence.jsonl')
    print(f'== {tag}: {run.name}')
    print('   kinds:', dict(kinds))
    print('   guarded records:', len(queries))
    if queries:
        print('   verdicts:', dict(Counter(q.get('verdict') for q in queries)))
        print('   rules:', dict(Counter(q.get('rule') for q in queries)))
        keys = sorted(queries[0].keys())
        print('   record keys:', keys)
        print('   first seq/sample:', queries[0].get('sequence'), queries[0].get('sample'),
              'last:', queries[-1].get('sequence'), queries[-1].get('sample'))
    fl = np.load(run / 'flight.npy')
    print('   flight.npy', fl.shape)
    s = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
    print('   summary: result', s.get('result'), 'halted', s.get('halted'),
          'gate_counts', s.get('gate_counts'), 'schema', s.get('evidence_schema'),
          'min clearance', s.get('obstacle_min_center_clearance_m'))
    cp = json.loads((run / 'contact_probe.json').read_text(encoding='utf-8'))
    print('   contact probe keys:', list(cp.keys())[:8] if isinstance(cp, dict) else type(cp))
    if isinstance(cp, dict):
        for k in ('polled_frames', 'contact_frames', 'unique_contact_poll_frames', 'peak_force_n', 'steps'):
            if k in cp:
                print('   ', k, cp[k])
