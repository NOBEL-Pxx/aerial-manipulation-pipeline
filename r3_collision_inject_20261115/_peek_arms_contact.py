import json
from pathlib import Path
R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\v3_visible_causal_20261120')
for arm in ('visible_v2_brake', 'visible_v3_brake'):
    rows = [json.loads(x) for x in (R / arm / 'global_frames.jsonl').read_text(encoding='utf-8').splitlines()]
    cf = sum(1 for r in rows if r.get('contact_frames'))
    peak = max((r.get('contact_frames') or {}).get('peak_force_n', 0) if isinstance(r.get('contact_frames'), dict) else 0 for r in rows)
    keys = sorted(rows[0].keys())
    print(arm, 'frames', len(rows), 'with_contact', cf, 'keys', keys)
