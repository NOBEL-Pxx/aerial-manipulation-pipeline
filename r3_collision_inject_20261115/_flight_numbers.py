import json, numpy as np
p = r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\policy_matrix_r36\centre\visible_centre_partial_w15_r36\global_frames.jsonl'
pos = {}
for line in open(p, encoding='utf-8'):
    d = json.loads(line); pos[d['frame']] = np.array(d['position'])
s = json.load(open(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\flight_audit_r37\summary.json', encoding='utf-8'))['arms']['centre_partial']['samples']
bad = [x for x in s if x['unknown'] or x['occupied']]
first, last = bad[0]['frame'], bad[-1]['frame']
seg = np.array([pos[f] for f in range(first, last + 1)])
length = np.linalg.norm(np.diff(seg, axis=0), axis=1).sum()
print('frames', len(bad), 'range', first, last, 'length', length, 'start', seg[0], 'end', seg[-1])
print('distance 306-693', np.linalg.norm(pos[693]-pos[306]))
print('distance 306-3258', np.linalg.norm(pos[3258]-pos[306]))
print('progress from first', pos[3258]-pos[306])
print('frames covered after 693', 2953-len(bad))
print('fraction uncovered', len(bad)/2953)
