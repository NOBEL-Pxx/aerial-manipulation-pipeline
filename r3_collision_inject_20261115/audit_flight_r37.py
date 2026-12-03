"""Audit known-free coverage of the full partial-arm flight, frame by frame.

The run records map deltas at sensing samples.  The sample index is offset from
the global simulation frame (sample 306 is global frame 536), so each delta is
anchored to the global frame with the identical logged position.  Reconstruct
the certificate in force at every frame and charge the exact capsule body
envelope on the frame-to-frame segment.  This is separate from the 15 s stop
audit, which only covers the final window.
"""
from pathlib import Path
import json
import sys

import numpy as np

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
sys.path.insert(0, str(ROOT))
import exact_geometry as eg

CELL = 0.75
RADIUS = 0.433
RUNS = {
    'centre_partial': ROOT / 'results/policy_matrix_r36/centre/visible_centre_partial_w15_r36',
    'exact_partial': ROOT / 'results/policy_matrix_r36/exact/visible_exact_partial_w15_r36',
}


def read_rows(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]


def key_list(points):
    return {(float(p[0]), float(p[1]), float(p[2])) for p in points}


def audit_arm(name, run):
    frames = read_rows(run / 'global_frames.jsonl')
    frames = sorted(frames, key=lambda d: d['frame'])
    pos = {int(d['frame']): np.asarray(d['position'], float) for d in frames}
    ev = read_rows(run / 'evidence.jsonl')
    deltas = []
    for d in ev:
        if d.get('kind') != 'map_delta':
            continue
        p = np.asarray(d['position'], float)
        cand = min(pos, key=lambda f: float(np.linalg.norm(pos[f] - p)))
        if np.linalg.norm(pos[cand] - p) > 1e-6:
            raise ValueError(f'map delta sample {d["sample"]} has no exact global frame')
        deltas.append((cand, d))
    # several deltas can share the stop-entry frame; apply in file order
    deltas.sort(key=lambda t: t[0])
    first_query = next(d for d in ev if d.get('kind') == 'guarded_query')
    first_frame = min(pos, key=lambda f: float(np.linalg.norm(pos[f] - np.asarray(first_query['position'], float))))
    stop_frame = deltas[-1][0]
    free = set()
    occ = set()
    di = 0
    flight = []
    first_uncovered = None
    for f in range(first_frame, stop_frame + 1):
        while di < len(deltas) and deltas[di][0] <= f:
            d = deltas[di][1]
            free -= key_list(d['removed_free'])
            free |= key_list(d['added_free'])
            occ -= key_list(d['removed_occupied'])
            occ |= key_list(d['added_occupied'])
            di += 1
        pts = np.asarray([pos[f], pos[f]], float) if f == first_frame else np.asarray([pos[f - 1], pos[f]], float)
        hit = eg.capsule_hits(pts, RADIUS, free, occ, cell=CELL)
        flight.append(dict(frame=f, time_s=float(f) / 60.0, unknown=hit['unknown'],
                           occupied=hit['occupied'], free_cells=len(free),
                           occupied_cells=len(occ),
                           x=float(pos[f][0]), y=float(pos[f][1]), z=float(pos[f][2])))
        if (hit['unknown'] or hit['occupied']) and first_uncovered is None:
            first_uncovered = dict(frame=f, unknown=hit['unknown'], occupied=hit['occupied'])
    bad = [x for x in flight if x['unknown'] or x['occupied']]
    groups = []
    if bad:
        start = prev = bad[0]['frame']
        for x in bad[1:]:
            if x['frame'] == prev + 1:
                prev = x['frame']
            else:
                groups.append((start, prev))
                start = prev = x['frame']
        groups.append((start, prev))
    path_length = float(sum(np.linalg.norm(pos[f] - pos[f - 1]) for f in range(first_frame + 1, stop_frame + 1)))
    return dict(
        arm=name,
        first_frame=first_frame,
        stop_entry_frame=stop_frame,
        frames=len(flight),
        path_length_m=path_length,
        uncovered_frames=len(bad),
        uncovered_fraction=len(bad) / len(flight),
        unknown_frames=sum(1 for x in flight if x['unknown']),
        occupied_frames=sum(1 for x in flight if x['occupied']),
        first_uncovered=first_uncovered,
        uncovered_groups=[dict(start=a, end=b, frames=b - a + 1) for a, b in groups],
        max_unknown=max(x['unknown'] for x in flight),
        max_occupied=max(x['occupied'] for x in flight),
        final_map=dict(free=len(free), occupied=len(occ)),
        samples=flight,
    )


out = dict(schema='flight_known_free_audit_v1', radius_m=RADIUS, cell_m=CELL,
           scope='global frame 536 (first clear query) to stop entry 3488; map deltas in force at each frame',
           arms={name: audit_arm(name, run) for name, run in RUNS.items()})
dest = ROOT / 'results/flight_audit_r37'
dest.mkdir(exist_ok=True)
(dest / 'summary.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
print(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != 'samples'} for k, v in out['arms'].items()}, indent=2))
