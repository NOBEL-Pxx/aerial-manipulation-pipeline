import json
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\certified_stop_20261120')
d = R / 'v0.35_d0.47'
for n in ('contact_probe.json',):
    t = json.loads((d / n).read_text(encoding='utf-8'))
    print(n, json.dumps(t)[:800])
