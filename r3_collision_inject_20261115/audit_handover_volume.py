"""Exact volume check for the 1.4 mm certificate-handover interval."""
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay, tube, CELL
from audit_exec_region import positions_of
from audit_monitor_lead import frames_of, in_force
from audit_voxel_volume import segment_box_distance, HALF, RENV

RENV = 0.4330
run = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_v2_20261119\unseen_guarded')
checks, _o, _f, _c = replay(run)
pos, sp, dh = frames_of(run, len(positions_of(run)))
n = len(pos)
tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
             for q, occ, free in checks], key=lambda x: x[0])
fidx = in_force(tl, n)
i = 3881
j = fidx[i]
free, occ = tl[j][3], tl[j][2]
p0, p1 = pos[i], pos[i + 1]
cap = tube(p0, p1, RENV)
outside = cap - free
print('frame', i, 'cert', j, 'tube outside centres', len(outside), sorted(outside)[:5])
hits = []
lo_box = None
hi_box = None
for c in free:
    pass
lo = np.floor((np.minimum(p0, p1) - RENV) / CELL - 0.5).astype(int)
hi = np.ceil((np.maximum(p0, p1) + RENV) / CELL + 0.5).astype(int)
for ix in range(lo[0], hi[0] + 1):
    for iy in range(lo[1], hi[1] + 1):
        for iz in range(lo[2], hi[2] + 1):
            c = (float(ix) * CELL, float(iy) * CELL, float(iz) * CELL)
            if c in free:
                continue
            d = segment_box_distance(p0, p1, np.asarray(c) - HALF, np.asarray(c) + HALF)
            if d < RENV:
                hits.append((round(d, 6), [round(v, 4) for v in c], c in occ))
print('exact volume hits', len(hits), 'nearest', sorted(hits)[:10])
print('centre-outside cell nearest', min((np.linalg.norm(np.asarray(c) - pos[i]) for c in outside), default=None))

summary = dict(
    schema='handover_volume_check_v1',
    run=run.name,
    frame=int(i),
    cert=int(j),
    cell=[8.25, -24.0, 8.25],
    centre_distance_to_body_m=0.43311480386989426,
    segment_to_box_distance_m=0.0,
    body_centre_inside_unknown_cube=True,
    body_centre_clearance_to_cube_face_m=round(float(min(
        min(p0 - np.array([8.25 - HALF, -24 - HALF, 8.25 - HALF])),
        min(np.array([8.25 + HALF, -24 + HALF, 8.25 + HALF]) - p0))), 6),
    tube_outside_centres=len(outside),
    exact_volume_hits=len(hits),
    note=('the 1.4 mm is a centre-to-centre reading; the body centre lies inside '
          'the unknown cube, so the volume intersection is not a 1.4 mm margin'))
OUT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\volumetric_semantics_r31')
OUT.mkdir(parents=True, exist_ok=True)
(OUT / 'handover_3881.json').write_text(
    __import__('json').dumps(summary, indent=1), encoding='utf-8')
print(summary)
