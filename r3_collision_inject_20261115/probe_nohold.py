import json
from pathlib import Path
import numpy as np

run = Path('results/r29_20261121/visible_occupied_safe_scan')
timeline = json.loads((run / 'timing.json').read_text())['scan_timeline']
frames = [json.loads(x) for x in (run / 'global_frames.jsonl').read_text().splitlines()]
rows = []
for e in timeline:
    gi = int(e['sample']) - 1
    if gi < 1 or gi + 1 >= len(frames):
        continue
    v0 = np.array(frames[gi - 1]['velocity'])
    v1 = np.array(frames[gi]['velocity'])
    v2 = np.array(frames[gi + 1]['velocity'])
    s0 = np.linalg.norm(v0)
    s1 = np.linalg.norm(v1)
    s2 = np.linalg.norm(v2)
    ref_before = np.linalg.norm(np.array(frames[gi]['requested_ref']) - np.array(frames[gi - 1]['requested_ref']))
    ref_after = np.linalg.norm(np.array(frames[gi + 1]['requested_ref']) - np.array(frames[gi]['requested_ref']))
    rows.append((s1 - s0, s2 - s1, ref_before, ref_after))
r = np.array(rows)
print('n', len(r))
print('prev dv p10/p50/p90', np.percentile(r[:, 0], [10, 50, 90]))
print('hold dv p10/p50/p90', np.percentile(r[:, 1], [10, 50, 90]))
print('hold more negative than prev', int((r[:, 1] < r[:, 0]).sum()), '/', len(r))
print('increment prev-hold p10/p50/p90', np.percentile(r[:, 0] - r[:, 1], [10, 50, 90]))
print('ref jump before p0/p50/p100', np.percentile(r[:, 2], [0, 50, 100]))
print('ref jump after p0/p50/p100', np.percentile(r[:, 3], [0, 50, 100]))
