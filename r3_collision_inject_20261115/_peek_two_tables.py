import json
from pathlib import Path
for name, p in (("HOLDOUT(window)", r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\certified_window_15cells_20261120\table.json'),
                ("BRAKE(grid)", r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\certified_stop_20261120\table.json')):
    t = json.loads(Path(p).read_text(encoding='utf-8'))
    rows = t['rows'] if isinstance(t, dict) and 'rows' in t else t
    print("==", name, len(rows))
    for r in rows:
        print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
