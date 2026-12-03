import json
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
for scene in ('visible_guarded', 'unseen_guarded'):
    ev = R / scene / 'evidence.jsonl'
    lines = open(ev, encoding='utf-8').read().strip().split('\n')
    print(scene, 'records:', len(lines))
    rec = json.loads(lines[0])
    print('keys:', list(rec)[:30])
    print('first:', json.dumps(rec, ensure_ascii=False)[:600])
    print()
