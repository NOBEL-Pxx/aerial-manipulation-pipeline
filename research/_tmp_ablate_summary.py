"""Summarise the ablation run: first refusal, halt point, barrier clearance, contact."""
import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_ablate_20261119\unseen_guarded_ablate')
BOX_C = np.array([7.529372469169174, -26.968663964602037, 8.0])
BOX_H = np.array([2.5, 2.5, 4.0])
LO, HI = BOX_C - BOX_H, BOX_C + BOX_H
BODY_R = 0.2505

summary = json.loads((ROOT / 'summary.json').read_text(encoding='utf-8'))
probe = json.loads((ROOT / 'contact_probe.json').read_text(encoding='utf-8'))
fl = np.load(ROOT / 'flight.npy')
print('flight frames', len(fl), 'result', summary['result'],
      'min centre clearance %.4f' % summary['obstacle_min_center_clearance_m'])
print('probe:', {k: probe.get(k) for k in ('polled_frames', 'contact_events',
      'total_sensor_contact_records', 'unique_contact_poll_frames',
      'first_contact_frame', 'last_contact_frame', 'max_net_force_N')})

q = [json.loads(x) for x in open(ROOT / 'evidence.jsonl', encoding='utf-8') if x.strip()]
q = [r for r in q if r.get('kind') in ('guarded_query', 'guarded_recheck')]
print('guarded records', len(q), 'verdicts', {v: sum(1 for r in q if r['verdict'] == v)
                                               for v in ('clear', 'blocked', 'undecidable')})
first_bad = next(r for r in q if r['verdict'] != 'clear')
print('first refusal: kind=%s sample=%s pos=%s v=%.3f horizon=%.3f cor_unknown=%d unverified=%d'
      % (first_bad['kind'], first_bad.get('sample'),
         np.round(first_bad['position'], 3).tolist(), np.linalg.norm(first_bad['velocity']),
         first_bad['horizon_m'], first_bad['corridor_unknown'], first_bad['unverified']))

d = np.maximum(np.maximum(LO - fl[:, :3], fl[:, :3] - HI), 0)
clear = np.linalg.norm(d, axis=1)
print('min centre clearance over run %.4f at frame %d' % (clear.min(), int(clear.argmin())))
touch = clear <= BODY_R + 0.01
print('geometry contact frames', int(touch.sum()),
      'range', (int(np.where(touch)[0][0]), int(np.where(touch)[0][-1])) if touch.any() else None)
i = int(clear.argmin())
print('frame %d pos %s' % (i, np.round(fl[i, :3], 3).tolist()))
sp = np.linalg.norm(np.diff(fl[:, :3], axis=0), axis=1) / (1 / 60.)
print('speed at min-clearance frame %.3f  mean last 30 frames %.3f'
      % (sp[max(0, i - 1)], sp[max(0, i - 30):i].mean()))
print('final pos', np.round(fl[-1, :3], 2).tolist(), 'frames', len(fl))
