import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119')
DT = 1 / 60.
BOX_C = np.array([7.529, -26.969, 8.000])
BOX_H = np.array([2.5, 2.5, 4.0])
LO, HI = BOX_C - BOX_H, BOX_C + BOX_H

fl = np.load(ROOT / 'visible_guarded' / 'flight.npy')
sp = np.linalg.norm(np.diff(fl[:, :3], axis=0), axis=1) / DT
i0 = 3234
print('visible: speed at first refusal (frame %d): %.3f m/s' % (i0, sp[i0 - 1]))
print('visible: speed mean over the 0.4 s before refusal: %.3f m/s' % sp[i0 - 24:i0].mean())
fin = fl[-1, :3]
d = np.maximum(np.maximum(LO - fin, fin - HI), 0)
print('visible: final root pos', np.round(fin, 3).tolist(), 'centre clearance %.4f m' % np.linalg.norm(d))
print('visible: root travel after first refusal: %.3f m'
      % np.linalg.norm(fin - fl[i0, :3]))
s = float(np.linalg.norm(fin - fl[i0, :3]))
v = float(sp[i0 - 1])
print('visible: implied mean deceleration over that travel: %.3f m/s2 (v^2/2s = %.3f)'
      % (v ** 2 / (2 * s), v ** 2 / (2 * s)))
print('visible: last frames speed %.4f m/s' % sp[-1])

cp = json.loads((ROOT / 'unseen_guarded' / 'contact_probe.json').read_text(encoding='utf-8'))
ev = cp['events']
print('\nunseen: stored contact records %d, first keys %s' % (len(ev), list(ev[0])[:10] if ev else None))
fr = np.array([e.get('frame', -1) for e in ev])
f1 = np.array([e.get('force_n', e.get('max_net_force_N', np.nan)) for e in ev], dtype=float)
if not np.isfinite(f1).any():
    for k in ev[0]:
        if 'force' in k.lower():
            f1 = np.array([e[k] for e in ev], dtype=float)
            print('using force field:', k)
            break
body = [e for e in ev if e.get('sensor') == 'body_contact']
arm = [e for e in ev if e.get('sensor') == 'arm_contact']
print('record split: body %d, arm %d' % (len(body), len(arm)))
print('frame range of stored records: %d..%d' % (fr.min(), fr.max()))
print('force percentiles (stored): p50 %.2f  p90 %.2f  max %.2f N'
      % (np.nanpercentile(f1, 50), np.nanpercentile(f1, 90), np.nanmax(f1)))
print('frames with force > 20 N: %d ; > 40 N: %d' % ((f1 > 20).sum(), (f1 > 40).sum()))

u = np.load(ROOT / 'unseen_guarded' / 'flight.npy')
spu = np.linalg.norm(np.diff(u[:, :3], axis=0), axis=1) / DT
print('\nunseen: speed during arm-contact window (3615-5241): mean %.3f, max %.3f m/s'
      % (spu[3615:5241].mean(), spu[3615:5241].max()))
print('unseen: root travel during that window: %.3f m' % (float(np.sum(spu[3615:5241])) * DT))
print('unseen: root position at window start/end:',
      np.round(u[3615, :3], 2).tolist(), np.round(u[5241, :3], 2).tolist())
print('unseen: final root pos', np.round(u[-1, :3], 2).tolist(),
      'distance to goal %.1f m' % np.linalg.norm(u[-1, :3] - np.array([40.465, -144.937, 8.0])))
