import json
from pathlib import Path
R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results')
for d in ('stop_margin_audit_20261119/baseline', 'fixed_anchor_audit_20261120/fixed_anchor'):
    p = R / d / 'global_frames.jsonl'
    rows = [json.loads(x) for x in p.read_text(encoding='utf-8').splitlines()]
    print(d, len(rows), sorted(rows[0].keys()))
    print('  frames', rows[0]['frame'], '->', rows[-1]['frame'])
    ph = {}
    for r in rows:
        ph[r.get('phase')] = ph.get(r.get('phase'), 0) + 1
    print('  phases', ph)
