"""Compare the predicted stop line with the executed stop sweep (r35).

Both paths are tested on the frozen refusal-time map with the same exact
capsule--AABB predicate and the same radius.  The earlier r34 audit reported
union counts (predicted 5, executed 7) but did not expose the two sets or the
trajectory offset between them.  This script reports:
  * the predicted and executed unknown-cell sets;
  * their intersection and two-sided differences;
  * the distance from every executed sample to the predicted polyline;
  * endpoint and along-axis offsets of the executed stop from the prediction.
"""
from pathlib import Path
import json
import sys

import numpy as np

PAPER = Path(__file__).resolve().parent
sys.path.insert(0, str(PAPER))
from exact_geometry import candidate_centres, polyline_box_distance

ROOT = PAPER.parent
CASE = ROOT / 'results/exact_gate_r33/visible_exact_la04_w15b'
OUT = ROOT / 'results/exact_gate_audit_r35'
RENV = .4330
EPS = .208
CELL = .75
HALF = CELL / 2
LATENCY = .467
DECEL = 2.85
LOOKAHEAD = .4


def load_map():
    free = {tuple(p) for p in json.loads((CASE / 'known_free_voxels.json').read_text())}
    occ = {tuple(p) for p in json.loads((CASE / 'occupied_voxels.json').read_text())}
    return free, occ


def hit_cells(points, radius, free, occ):
    pts = np.asarray(points, float)
    out = {}
    for c in candidate_centres(pts, radius, cell=CELL):
        key = (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))
        if key in free and key not in occ:
            continue
        lo = c * CELL - HALF
        hi = c * CELL + HALF
        if polyline_box_distance(pts, lo, hi) <= radius + 1e-9:
            out[key] = 'occupied' if key in occ else 'unknown'
    return out


def dist_to_polyline(point, poly):
    d = np.inf
    for a, b in zip(poly[:-1], poly[1:]):
        ab = b - a
        t = float(np.clip(np.dot(point - a, ab) / max(np.dot(ab, ab), 1e-12), 0., 1.))
        d = min(d, float(np.linalg.norm(point - (a + t * ab))))
    # the polyline is closed, so an endpoint also counts
    d = min(d, float(np.linalg.norm(point - poly[-1])))
    return d


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    free, occ = load_map()
    g = [json.loads(x) for x in (CASE / 'global_frames.jsonl').read_text().splitlines()]
    pos = np.asarray([r['position'] for r in g], float)
    vel = np.asarray([r['velocity'] for r in g], float)
    summary = json.loads((CASE / 'summary.json').read_text())
    refusal = next(e for e in summary['events'] if e['kind'] == 'stop_entered')
    p_ref = np.asarray(refusal['position'], float)
    v_ref = np.asarray(refusal['velocity'], float)
    idx = int(np.argmin(np.linalg.norm(pos - p_ref, axis=1)))
    assert np.linalg.norm(pos[idx] - p_ref) < 1e-9

    speed = float(np.linalg.norm(v_ref))
    p = p_ref + v_ref * LOOKAHEAD
    brake = LATENCY * speed + speed * speed / (2 * DECEL)
    direction = v_ref / speed if speed > 1e-9 else np.zeros(3)
    stations = max(1, int(np.ceil(brake / .02)))
    pred = np.array([p + direction * (brake * i / stations) for i in range(stations + 1)])
    actual = pos[idx:]

    # The actual path is what physically executed; the predicted line is the
    # straight line the gate queried.  The distance from every executed sample
    # to that line measures how far the prediction is from the execution.
    dev = np.array([dist_to_polyline(x, pred) for x in actual])
    last_dev = float(dev[-1])
    max_dev = float(dev.max())

    row = dict(
        schema='exact_stop_prediction_vs_execution_v1',
        case=str(CASE.relative_to(ROOT)),
        refusal_index=idx,
        speed_m_s=speed,
        prediction=dict(brake_m=brake, length_m=brake,
                        start=p.tolist(), end=pred[-1].tolist(),
                        stations=len(pred), lookahead_s=LOOKAHEAD),
        execution=dict(length_m=float(np.linalg.norm(np.diff(actual, axis=0), axis=1).sum()),
                       start=actual[0].tolist(), end=actual[-1].tolist(),
                       final_speed_m_s=float(np.linalg.norm(vel[-1])),
                       rise_m=float(actual[-1, 2] - actual[0, 2]),
                       predicted_rise_m=float(pred[-1, 2] - pred[0, 2]),
                       endpoint_distance_m=float(np.linalg.norm(actual[-1] - pred[-1]),
                                                 ),
                       max_distance_to_prediction_m=max_dev,
                       final_distance_to_prediction_m=last_dev),
        map=dict(known_free=len(free), occupied=len(occ), cell_m=CELL),
        audit={},
    )
    for key, radius in [('r_env', RENV), ('r_env_eps', RENV + EPS)]:
        ps = hit_cells(pred, radius, free, occ)
        es = hit_cells(actual, radius, free, occ)
        ps_keys = {c for c, lab in ps.items() if lab == 'unknown'}
        es_keys = {c for c, lab in es.items() if lab == 'unknown'}
        rows = dict(
            radius_m=radius,
            predicted_unknown=len(ps_keys),
            executed_unknown=len(es_keys),
            intersection=len(ps_keys & es_keys),
            missed_by_prediction=sorted([list(c) for c in (es_keys - ps_keys)]),
            predicted_only=sorted([list(c) for c in (ps_keys - es_keys)]),
            predicted_cells=sorted([list(c) for c in ps_keys]),
            executed_cells=sorted([list(c) for c in es_keys]),
            executed_unknown_centres=[list(c) for c in sorted(es_keys)],
        )
        row['audit'][key] = rows

    # Clause-level containment: actual path is in known-free if no unknown
    # cube is hit.  A set difference is the reason the two counts differ.
    (OUT / 'summary.json').write_text(json.dumps(row, indent=2), encoding='utf-8')
    print(json.dumps(row, indent=2))


if __name__ == '__main__':
    main()
