import json
from pathlib import Path
p = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\braking_boundary_15cells_20261120\table.json')
t = json.loads(p.read_text(encoding='utf-8'))
rows = t['rows'] if isinstance(t, dict) and 'rows' in t else t
print(type(t), (list(t.keys()) if isinstance(t, dict) else ''))
print(len(rows))
for r in rows[:3]:
    print(r)
print('---')
for r in rows:
    print(r.get('cell'), {k: v for k, v in r.items() if 'speed' in k or 'err' in k or 'contact' in k or 'halt' in k})
