"""Round 14 audit v3: how much free-carving lands inside the box after the gate's filter."""
import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_ablate_20261119\unseen_guarded_ablate')
BOX = np.array([7.529372469169174, -26.968663964602037, 8.0])
HALF = np.array([2.5, 2.5, 4.0])

recs = [json.loads(x) for x in open(ROOT / 'evidence.jsonl', encoding='utf-8') if x.strip()]
md = [r for r in recs if r.get('kind') == 'map_delta']
inside = lambda c: np.all(np.abs(np.asarray(c, float) - BOX) <= HALF + 1e-9)

tot_free = sum(len(r.get('added_free') or []) for r in md)
in_box = sum(1 for r in md for c in (r.get('added_free') or []) if inside(c))
recs_with = [r for r in md if any(inside(c) for c in (r.get('added_free') or []))]
print('map_delta records %d, added_free cells %d, of which inside the box %d (%.1f%%)'
      % (len(md), tot_free, in_box, 100. * in_box / max(1, tot_free)))
print('records adding free inside the box: %d, samples %s..%s'
      % (len(recs_with), recs_with[0]['sample'] if recs_with else None,
         recs_with[-1]['sample'] if recs_with else None))
after = [r for r in recs_with if r['sample'] > 3306]
print('of those, after the first refusal (sample 3306): %d' % len(after))
print('total added_occupied inside box:',
      sum(1 for r in md for c in (r.get('added_occupied') or []) if inside(c)))
