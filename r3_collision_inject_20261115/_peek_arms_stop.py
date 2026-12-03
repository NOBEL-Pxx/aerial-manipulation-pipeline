import json
from pathlib import Path
R = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\v3_visible_causal_20261120')
for arm in ('visible_v2_brake', 'visible_v3_brake'):
    s = json.loads((R / arm / 'summary.json').read_text(encoding='utf-8'))
    print(arm, json.dumps(s.get('stop'), ensure_ascii=False))
    print('  result', s.get('result'), 'contact_frames', s.get('contact_frames'),
          'min_center_dist', s.get('min_center_distance'))
