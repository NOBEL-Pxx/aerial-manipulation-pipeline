import json
from pathlib import Path
old = Path(__file__).resolve().parent.parent / 'results/certified_stop_20261120/table.json'
rows = json.loads(old.read_text(encoding='utf-8'))
sp = [(r['cell'], r['end_speed_m_s'], r['end_anchor_error_m'], r['certified_def2']) for r in rows]
print('speed', min(x[1] for x in sp), max(x[1] for x in sp))
print('err', min(x[2] for x in sp), max(x[2] for x in sp))
for x in sp:
    print(x)
