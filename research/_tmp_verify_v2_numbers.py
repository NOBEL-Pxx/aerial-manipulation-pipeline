import json, os
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
runs = json.load(open(ROOT / 'results.json', encoding='utf-8'))
print('runs:', len(runs))
for r in runs:
    name = r.get('name') or r.get('scene') or '?'
    keys = {k: r[k] for k in r if k in ('result', 'obstacle_min_center_clearance_m', 'contact_events',
             'total_sensor_contact_records', 'first_contact_frame', 'last_contact_frame',
             'max_net_force_N', 'polled_frames', 'frames')}
    print(name, json.dumps(keys, ensure_ascii=False))

for scene in sorted(p.name for p in ROOT.iterdir() if p.is_dir() and p.name != 'source'):
    d = ROOT / scene
    ev = d / 'evidence.jsonl'
    if not ev.exists():
        continue
    counts = {}
    for line in open(ev, encoding='utf-8'):
        try:
            rec = json.loads(line)
        except Exception:
            continue
        v = rec.get('verdict') or rec.get('gate') or rec.get('decision')
        if isinstance(v, str):
            counts[v] = counts.get(v, 0) + 1
    print(scene, counts)
