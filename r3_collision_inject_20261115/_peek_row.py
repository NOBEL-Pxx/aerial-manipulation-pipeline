import json
from pathlib import Path
p = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\stop_margin_audit_20261119\baseline\global_frames.jsonl')
rows = [json.loads(x) for x in p.read_text(encoding='utf-8').splitlines()]
for r in rows[:2]:
    print(r)
print('...')
for r in rows[-2:]:
    print(r)
