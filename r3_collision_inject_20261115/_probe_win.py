import json, pathlib, numpy as np
from scipy.spatial import cKDTree
ROOT = pathlib.Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
run = ROOT / 'results/second_gate_v4_20261120/unseen_v4_cell'
fr = [json.loads(x) for x in (run / 'global_frames.jsonl').read_text(encoding='utf-8').splitlines()]
pos = np.asarray([f['position'] for f in fr], float)
ref = np.asarray([f['requested_ref'] for f in fr], float)
ts = np.asarray([f['time_s'] for f in fr], float)
cruise = np.asarray([f['phase'] == 'Inspect route' for f in fr])
dense = []
for i in range(len(ref) - 1):
    a, b = ref[i], ref[i + 1]
    n = max(1, int(np.linalg.norm(b - a) / 0.02) + 1)
    for t in np.linspace(0, 1, n):
        dense.append(a + t * (b - a))
dense = np.asarray(dense)
tree = cKDTree(dense)
d, idx = tree.query(pos)
win = cruise & (ts >= 62.65) & (ts <= 88.47)
raw = d[win]
print('window frames', int(win.sum()), 'raw min/max/std', float(raw.min()), float(raw.max()), float(raw.std()))
# also without trimming: exact spread of the window distance to the reference polyline
print('pcts', np.percentile(raw, [0, 1, 50, 99, 100]))
tw = ts[win]
sat = raw >= 1.1999
print('frames at ceiling %.4f' % sat.mean(), 'first sat time', float(tw[sat][0]),
      'last unsat', float(tw[~sat][-1]) if (~sat).any() else None,
      'unsat count', int((~sat).sum()),
      'unsat max', float(raw[~sat].max()) if (~sat).any() else None)
