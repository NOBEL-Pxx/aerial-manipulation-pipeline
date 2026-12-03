"""Audit one stop certificate against the motion it actually authorizes.

At sample 450 the exact late-strict branch returns CLEAR from 8 checked cells.
This script asks whether the body it then executes, during the certificate's
own control interval, stays inside the same checked set.  It deliberately
separates three objects: the certificate's predicted-stop sweep, the body at
the query instant, and the frame-to-frame body capsule after the query.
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
RUN = ROOT / 'results/geometry_branch_r37/exact/visible_exact_late_strict_r37'
OUT = ROOT / 'results/certificate_motion_r38'


def rows():
    return [json.loads(x) for x in (RUN / 'evidence.jsonl').read_text(encoding='utf-8').splitlines() if x.strip()]


def key(points):
    return {(float(p[0]), float(p[1]), float(p[2])) for p in points}


def collect_cells(points, free, occupied):
    """Return the candidate cells the exact predicate actually examines."""
    centres = eg.candidate_centres(np.asarray(points, float), RADIUS, CELL)
    out = []
    half = CELL / 2.0
    for c in centres:
        k = (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))
        d = eg.polyline_box_distance(np.asarray(points, float),
                                     c * CELL - half, c * CELL + half)
        if d <= RADIUS + 1e-9:
            out.append(dict(key=list(k), distance_m=float(d),
                            label='occupied' if k in occupied else
                                  'free' if k in free else 'unknown'))
    return out


def main():
    ev = rows()
    flight = np.load(RUN / 'flight.npy').astype(float)
    deltas = []
    for d in ev:
        if d.get('kind') != 'map_delta':
            continue
        p = np.asarray(d['position'], float)
        i = int(np.argmin(np.linalg.norm(flight - p, axis=1)))
        if np.linalg.norm(flight[i] - p) > 1e-6:
            raise ValueError(f'unanchored delta at sample {d["sample"]}')
        deltas.append((i, d))
    deltas.sort(key=lambda t: t[0])

    free, occ = set(), set()
    di = 0
    maps = {}
    for f in range(0, 476):
        while di < len(deltas) and deltas[di][0] <= f:
            d = deltas[di][1]
            free -= key(d['removed_free'])
            free |= key(d['added_free'])
            occ -= key(d['removed_occupied'])
            occ |= key(d['added_occupied'])
            di += 1
        if f >= 440:
            maps[f] = (set(free), set(occ))

    q450 = next(d for d in ev if d.get('kind') == 'prospective_check' and d.get('sample') == 450)
    q474 = next(d for d in ev if d.get('kind') == 'prospective_check' and d.get('sample') == 474)
    p = np.asarray(q450['position'], float)
    v = np.asarray([
        0.14517302811145782, -0.4657962918281555, 1.4868648577248678e-05
    ])
    look = q450['lookahead_s']
    brake = float(q450['brake_m'])
    stations = int(q450['stations']) - 1
    speed = float(np.linalg.norm(v))
    direction = v / speed
    start = p + v * look
    pred = np.asarray([start + direction * (brake * i / stations)
                       for i in range(stations + 1)])
    free450, occ450 = maps[450]
    cert = eg.capsule_hits(pred, RADIUS, free450, occ450, cell=CELL)
    cert_cells = collect_cells(pred, free450, occ450)

    body = eg.capsule_hits(np.asarray([p, p]), RADIUS, free450, occ450, cell=CELL)
    query_segment = eg.capsule_hits(np.asarray([flight[449], flight[450]]), RADIUS, free450, occ450, cell=CELL)

    # Unknown cells physically touched by the zero-length body at the query pose.
    centres = eg.candidate_centres(np.asarray([p, p]), RADIUS, CELL)
    body_unknown = []
    for c in centres:
        k = (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))
        d = eg.polyline_box_distance(np.asarray([p, p]),
                                     c * CELL - CELL / 2.0, c * CELL + CELL / 2.0)
        if d <= RADIUS + 1e-9 and k not in free450 and k not in occ450:
            body_unknown.append([k[0], k[1], k[2]])

    cert_keys = {tuple(c['key']) for c in cert_cells}
    body_keys = {tuple(k) for k in body_unknown}
    cert_body_intersection = sorted(cert_keys & body_keys)

    frames = {}
    for f in range(450, 475):
        free_f, occ_f = maps[f]
        pts = np.asarray([flight[f], flight[f]]) if f == 450 else np.asarray([flight[f - 1], flight[f]])
        h = eg.capsule_hits(pts, RADIUS, free_f, occ_f, cell=CELL)
        unknown_keys = []
        for c in eg.candidate_centres(pts, RADIUS, CELL):
            k = (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))
            d = eg.polyline_box_distance(pts, c * CELL - CELL / 2.0, c * CELL + CELL / 2.0)
            if d <= RADIUS + 1e-9 and k not in free_f and k not in occ_f:
                unknown_keys.append([k[0], k[1], k[2]])
        frames[f] = dict(unknown=int(h['unknown']), occupied=int(h['occupied']),
                         unknown_cells=unknown_keys,
                         segment_start=None if f == 450 else f - 1, segment_end=f,
                         position=[float(x) for x in flight[f]])

    interval = {f: frames[f] for f in range(451, 475)}
    uncovered = [f for f, r in interval.items() if r['unknown'] or r['occupied']]
    covered = [f for f, r in interval.items() if not r['unknown'] and not r['occupied']]
    path_450_to_463 = float(sum(np.linalg.norm(flight[f] - flight[f - 1]) for f in range(451, 464)))
    uncovered_cells = sorted({tuple(k) for f in uncovered for k in frames[f]['unknown_cells']})
    total_unknown_cell_frames = sum(frames[f]['unknown'] for f in uncovered)

    out = dict(
        schema='certificate_vs_executed_motion_v1',
        query=dict(sample=q450['sample'], verdict=q450['verdict'], geometry=q450['geometry'],
                   cells=q450['cells'], unknown_cells=q450['unknown_cells'],
                   occupied_cells=q450['occupied_cells'], brake_m=q450['brake_m'],
                   lookahead_s=q450['lookahead_s'], stations=q450['stations']),
        recomputed_certificate=cert,
        certificate_cells=cert_cells,
        body_at_query=body,
        body_unknown_cells=body_unknown,
        query_segment_449_450=query_segment,
        certificate_cells_vs_body_unknown=dict(intersection=cert_body_intersection,
                                               count=len(cert_body_intersection)),
        next_query_sample=q474['sample'],
        control_interval=[451, 474],
        interval_uncovered=uncovered,
        interval_covered=covered,
        interval_uncovered_frames=len(uncovered),
        interval_covered_frames=len(covered),
        first_covered_frame=min(covered) if covered else None,
        path_450_to_463_m=path_450_to_463,
        interval_total_unknown_cell_frames=total_unknown_cell_frames,
        interval_unknown_cells=[[float(x) for x in k] for k in uncovered_cells],
        frame_unknown=[[f, frames[f]['unknown']] for f in range(451, 475)],
        conclusion=('the stop certificate at sample 450 checks a forward stop sweep; '
                    'the body at that instant already touches unknown cubes, and the '
                    'first 12 executed frames after the certificate still do so'),
        note=('frame 450 uses segment 449-450 and belongs to the preceding control '
              'interval; frames 451-474 are governed by the sample-450 certificate'),
    )
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
