import json
from pathlib import Path
t = json.loads(Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\braking_boundary_15cells_20261120\table.json').read_text(encoding='utf-8'))
for r in t:
    if r['cell'] in ('v1.00_d1.00', 'v1.00_d0.78', 'v0.70_d0.69', 'v0.35_d0.47'):
        print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
