"""Validate the supercover against a 1e-4 m dense sampling, and inspect mismatches."""
import json, numpy as np, random
from pathlib import Path
import importlib.util

spec = importlib.util.spec_from_file_location(
    'aud', Path(__file__).with_name('audit_supercover_gap.py'))
aud = importlib.util.module_from_spec(spec)
spec.loader.exec_module(aud)

random.seed(0)
bad = 0
for _ in range(300):
    p0 = np.array([random.uniform(-6, 10), random.uniform(-40, -20), random.uniform(7.5, 8.5)])
    d = np.array([random.uniform(-1, 1), random.uniform(-1, 1), random.uniform(-.3, .3)])
    p1 = p0 + d / np.linalg.norm(d) * random.uniform(.4, 1.5)
    sc = aud.supercover(p0, p1)
    ts = np.linspace(0, 1, 20001)
    pts = p0 + np.array([p1 - p0]) * ts[:, None]
    dense = {aud.key(p) for p in pts}
    if sc != dense:
        bad += 1
        if bad < 3:
            print('MISMATCH', p0, p1, 'supercover-dense', sc - dense, 'dense-supercover', dense - sc)
print('self-test segments with mismatch:', bad, '/ 300')

# mismatch inspection in the runs where replay != recorded
for rel in ['results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate',
            'results/braking_boundary_20261120/v0.35_d1.00']:
    run = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划') / rel
    ev = [json.loads(x) for x in (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
    seqs = [r['sequence'] for r in ev]
    print(rel, 'sequence monotone:', all(a <= b for a, b in zip(seqs, seqs[1:])), 'n', len(seqs))
    q = [r for r in ev if r['kind'] == 'guarded_query']
    print('  queries with repeated segment id:', len(q) - len({r['segment'] for r in q}))
    print('  targets identical per segment:',
          all(len({tuple(r['target']) for r in q if r['segment'] == s}) == 1 for s in {r['segment'] for r in q}))
