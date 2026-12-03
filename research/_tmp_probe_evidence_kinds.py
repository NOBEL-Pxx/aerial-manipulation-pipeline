import json
from collections import Counter
from pathlib import Path

R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
for scene in ('visible_guarded', 'unseen_guarded'):
    recs = [json.loads(l) for l in open(R / scene / 'evidence.jsonl', encoding='utf-8') if l.strip()]
    kinds = Counter(r.get('kind') for r in recs)
    print(scene, dict(kinds))
    for r in recs:
        if r.get('kind') != 'map_delta':
            print('  sample record:', json.dumps({k: r[k] for k in list(r)[:14]}, ensure_ascii=False)[:700])
            break
    print()
