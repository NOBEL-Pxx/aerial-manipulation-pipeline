"""Inspect evidence/frame schemas of two completed runs (read-only)."""
import json, collections, sys
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
RUNS = [
    ROOT / 'results/braking_boundary_20261120/v0.35_d0.70',
    ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded',
    ROOT / 'results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate',
]

for run in RUNS:
    print('=' * 20, run)
    if not run.exists():
        print('MISSING'); continue
    ev = run / 'evidence.jsonl'
    if ev.exists():
        kinds = collections.Counter()
        sample = {}
        for line in ev.read_text(encoding='utf-8').splitlines():
            r = json.loads(line)
            k = r.get('kind', '?')
            kinds[k] += 1
            sample.setdefault(k, r)
        print('kinds:', dict(kinds))
        for k, r in sample.items():
            print('---', k, 'keys:', list(r.keys()))
            print('   ', json.dumps(r, ensure_ascii=False)[:400])
    gf = run / 'global_frames.jsonl'
    if gf.exists():
        rows = [json.loads(x) for x in gf.read_text(encoding='utf-8').splitlines()]
        print('global_frames rows:', len(rows), 'keys:', list(rows[0].keys()))
        print('   first:', json.dumps(rows[0], ensure_ascii=False)[:400])
    for name in ('summary.json', 'contact_probe.json'):
        p = run / name
        if p.exists():
            d = json.loads(p.read_text(encoding='utf-8'))
            print(name, 'keys:', list(d.keys())[:20])
