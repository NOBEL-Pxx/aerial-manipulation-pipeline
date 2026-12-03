"""Full-flight known-free audit for the two late-strict geometry-branch arms.

The new runs store positions in flight.npy from takeoff through the 15 s stop,
with array index equal to the global sample index. Map deltas are anchored to
that index by exact position match.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT))
import exact_geometry as eg

CELL = .75
RADIUS = .433
RUNS = {
    'centre': ROOT / 'results/geometry_branch_r37/centre/visible_centre_late_strict_r37',
    'exact': ROOT / 'results/geometry_branch_r37/exact/visible_exact_late_strict_r37',
}


def read_rows(path):
    return [json.loads(x) for x in path.read_text(encoding='utf-8').splitlines() if x.strip()]


def keys(points):
    return {(float(p[0]), float(p[1]), float(p[2])) for p in points}


def audit(name, run):
    flight = np.load(run / 'flight.npy').astype(float)
    ev = read_rows(run / 'evidence.jsonl')
    deltas = []
    for d in ev:
        if d.get('kind') != 'map_delta':
            continue
        p = np.asarray(d['position'], float)
        idx = int(np.argmin(np.linalg.norm(flight - p, axis=1)))
        if np.linalg.norm(flight[idx] - p) > 1e-6:
            raise ValueError(f'map delta at sample {d["sample"]} has no exact flight index')
        deltas.append((idx, d))
    deltas.sort(key=lambda t: t[0])
    first = next(d for d in ev if d.get('kind') == 'guarded_query')
    first_frame = int(np.argmin(np.linalg.norm(flight - np.asarray(first['position'], float), axis=1)))
    stop_frame = len(flight) - 901
    free, occ = set(), set()
    di = 0
    rows = []
    for f in range(first_frame, stop_frame + 1):
        while di < len(deltas) and deltas[di][0] <= f:
            d = deltas[di][1]
            free -= keys(d['removed_free'])
            free |= keys(d['added_free'])
            occ -= keys(d['removed_occupied'])
            occ |= keys(d['added_occupied'])
            di += 1
        pts = np.asarray([flight[f], flight[f]]) if f == first_frame else np.asarray([flight[f - 1], flight[f]])
        hit = eg.capsule_hits(pts, RADIUS, free, occ, cell=CELL)
        rows.append(dict(frame=f, unknown=hit['unknown'], occupied=hit['occupied']))
    bad = [r for r in rows if r['unknown'] or r['occupied']]
    groups = []
    if bad:
        a = b = bad[0]['frame']
        for r in bad[1:]:
            if r['frame'] == b + 1:
                b = r['frame']
            else:
                groups.append(dict(start=a, end=b, frames=b - a + 1))
                a = b = r['frame']
        groups.append(dict(start=a, end=b, frames=b - a + 1))
    path = float(sum(np.linalg.norm(flight[f] - flight[f - 1]) for f in range(first_frame + 1, stop_frame + 1)))
    return dict(arm=name, first_frame=first_frame, stop_entry_frame=stop_frame, frames=len(rows),
                path_length_m=path, uncovered_frames=len(bad),
                uncovered_fraction=len(bad) / len(rows),
                unknown_frames=sum(1 for r in rows if r['unknown']),
                occupied_frames=sum(1 for r in rows if r['occupied']),
                uncovered_groups=groups, max_unknown=max(r['unknown'] for r in rows),
                max_occupied=max(r['occupied'] for r in rows),
                final_map=dict(free=len(free), occupied=len(occ)))


out = dict(schema='geometry_branch_flight_audit_v1', radius_m=RADIUS, cell_m=CELL,
           arms={n: audit(n, p) for n, p in RUNS.items()})
dest = ROOT / 'results/geometry_branch_r37'
(dest / 'flight_summary.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
print(json.dumps(out, indent=2))
