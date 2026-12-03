"""Diagnose why replay disagrees with the recorded verdict on some ablate queries."""
import json, numpy as np
from pathlib import Path
import importlib.util

spec = importlib.util.spec_from_file_location('aud', Path(__file__).with_name('audit_supercover_gap.py'))
aud = importlib.util.module_from_spec(spec); spec.loader.exec_module(aud)

run = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划') / 'results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate'
ev = [json.loads(x) for x in (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
deltas = [r for r in ev if r['kind'] == 'map_delta']

q = [r for r in ev if r['kind'] == 'guarded_query' and r['sequence'] == 251][0]
pos = np.asarray(q['position'], float); tgt = np.asarray(q['target'], float)
delta = tgt - pos; dist = float(np.linalg.norm(delta))
end = pos + delta * (q['horizon_m'] / max(dist, 1e-9))
centers = np.linspace(pos, end, max(2, int(q['horizon_m'] / .2) + 1))
cor = {aud.key(p) for p in centers}
print('query position', pos, 'horizon', q['horizon_m'])
print('corridor cells', cor)

for c in sorted(cor):
    add = [(d['sequence'], d['sample'], 'add_free') for d in deltas if list(c) in [list(x) for x in d['added_free']]]
    rem = [(d['sequence'], d['sample'], 'rm_free') for d in deltas if list(c) in [list(x) for x in d['removed_free']]]
    occ = [(d['sequence'], d['sample'], 'add_occ') for d in deltas if list(c) in [list(x) for x in d['added_occupied']]]
    print(c, 'add', add[:2], 'rem', rem[:2], 'occ', occ[:2])

# how many deltas precede the query, and what the gate reported
idx = [i for i, r in enumerate(ev) if r is q][0]
print('event index of query', idx, 'deltas before', sum(1 for r in ev[:idx] if r['kind'] == 'map_delta'))
print('recorded fields: total', q['total'], 'unknown', q['unknown'], 'free', q['free'],
      'cor_top', q['corridor_total'], 'cor_free', q['corridor_free'], 'cor_unk', q['corridor_unknown'],
      'unverified', q['unverified'])
print('recorded sample_cells', q['sample_cells'][:6], '... n', len(q['sample_cells']))
