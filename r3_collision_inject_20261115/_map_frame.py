import json, numpy as np
d = r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\policy_matrix_r36\centre\visible_centre_partial_w15_r36'
frames = [json.loads(x) for x in open(d + r'\global_frames.jsonl', encoding='utf-8')]
print('frame range', frames[0]['frame'], frames[-1]['frame'], 'n', len(frames))
ev = [json.loads(x) for x in open(d + r'\evidence.jsonl', encoding='utf-8')]
md = [x for x in ev if x.get('kind') == 'map_delta']
pos = np.array([f['position'] for f in frames]); fr = np.array([f['frame'] for f in frames])
for x in md[:2] + md[-2:]:
    p = np.array(x['position'])
    i = np.argmin(np.linalg.norm(pos - p, axis=1))
    print('sample', x['sample'], 'nearest frame', fr[i], 'dist', np.linalg.norm(pos[i]-p), 'pos', p)
# check stop event frame from summary
s = json.load(open(d + r'\summary.json', encoding='utf-8'))
print('stop event pos', s['events'][0]['position'])
print('nearest frame', fr[np.argmin(np.linalg.norm(pos - np.array(s['events'][0]['position']), axis=1))])
