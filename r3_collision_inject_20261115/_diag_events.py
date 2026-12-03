import json, collections
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
runs = ['results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate',
        'results/braking_boundary_20261120/v0.35_d1.00',
        'results/braking_boundary_20261120/v0.35_d0.70',
        'results/guarded_fallback_gui_v2_20261119/unseen_guarded']
for rel in runs:
    ev = [json.loads(x) for x in (R / rel / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
    print(rel, dict(collections.Counter(r['kind'] for r in ev)))
    cfg = R / rel / 'config.json'
    if cfg.exists():
        c = json.loads(cfg.read_text(encoding='utf-8'))
        env = c.get('env') or c.get('environment') or {}
        print('  config keys', list(c)[:8])
        print('  ABLATE_BOX', env.get('WM_ABLATE_BOX'), 'BARRIER_UNSEEN', env.get('WM_BARRIER_UNSEEN'))
