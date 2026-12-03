import json, math
from pathlib import Path
import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
R = ROOT / 'results/second_gate_v4_20261120'
V3 = ROOT / 'results/v3_visible_causal_20261120'
BARRIER = np.asarray([7.529372469169174, -26.968663964602037, 8.0])
SCALE = np.asarray([5., 5., 8.])


def boxdist(p):
    d = np.abs(np.asarray(p, float) - BARRIER) - SCALE / 2
    return float(np.linalg.norm(np.maximum(d, 0.)))


def norm(v):
    return sum(x * x for x in v) ** .5


runs = [('v4_cell', R / 'visible_v4_cell'), ('v4_doc', R / 'visible_v4_doc'),
        ('v3_arm', V3 / 'visible_v3_brake'), ('v2_arm', V3 / 'visible_v2_brake'),
        ('v4_unseen', R / 'unseen_v4_cell')]
out = {}
for name, run in runs:
    s = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
    ev = [json.loads(x) for x in (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
    q = [r for r in ev if r['kind'] == 'guarded_query']
    counts = {}
    for r in q:
        counts[r['verdict']] = counts.get(r['verdict'], 0) + 1
    stop = (s.get('stop') or {})
    ref = stop.get('refusal') or {}
    frames = [json.loads(x) for x in (run / 'global_frames.jsonl').read_text(encoding='utf-8').splitlines() if x.strip()]
    first_contact = None
    base = 0
    for r in frames:
        if int(r.get('contact_frames') or 0) > base:
            first_contact = r['frame']
            break
    row = dict(arm=name, queries=len(q), verdicts=counts, frames=len(frames),
               refusal_pos=None, clearance_m=None, stop_entry_s=None,
               end_speed_mm_s=None, end_error_mm=None, contact_frames=0,
               first_contact_frame=first_contact,
               known_free=s.get('known_free_voxels'), occupied=s.get('occupied_voxels'))
    if ref.get('position'):
        row['refusal_pos'] = [round(x, 4) for x in ref['position']]
        row['clearance_m'] = round(boxdist(ref['position']), 4)
    w = stop.get('window') or {}
    if w:
        row['stop_entry_s'] = w.get('entry_s')
        row['end_speed_mm_s'] = round(w['speed_end_m_s'] * 1e3, 3)
        row['end_error_mm'] = round(w['anchor_error_end_m'] * 1e3, 3)
    last = frames[-1] if frames else {}
    row['contact_frames'] = int(last.get('contact_frames') or 0)
    out[name] = row
    print(name, json.dumps(row, ensure_ascii=False))
(R / 'arms.json').write_text(json.dumps(out, indent=2), encoding='utf-8')
