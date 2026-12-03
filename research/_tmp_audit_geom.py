import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
cfg = json.loads((ROOT / 'unseen_guarded' / 'config.json').read_text(encoding='utf-8'))
print('config keys:', list(cfg)[:40])
for k in ('barrier', 'barrier_center', 'barrier_half', 'obstacle', 'gate', 'scene'):
    if k in cfg:
        print(k, '=', cfg[k])
sm = json.loads((ROOT / 'unseen_guarded' / 'summary.json').read_text(encoding='utf-8'))
print('\nsummary keys:', list(sm)[:40])
for k, v in sm.items():
    if isinstance(v, (int, float, str)) or (isinstance(v, list) and len(v) < 12):
        print(' ', k, '=', v)
cp = json.loads((ROOT / 'unseen_guarded' / 'contact_probe.json').read_text(encoding='utf-8'))
print('\ncontact_probe keys:', list(cp)[:40])
for k, v in cp.items():
    if isinstance(v, (int, float, str)) or (isinstance(v, list) and len(v) < 12):
        print(' ', k, '=', v)

fl = np.load(ROOT / 'unseen_guarded' / 'flight.npy')
for i in (3383, 3615, 4000, 5130, 5241, 11000):
    print('flight[%d] =' % i, np.round(fl[i][:3], 3).tolist())
