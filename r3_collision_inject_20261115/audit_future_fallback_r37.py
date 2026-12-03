"""Audit the real Fallback executed from the 0.4 s future state."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
PAPER = ROOT / 'r3_collision_inject_20261115'
sys.path.insert(0, str(PAPER))
sys.path.insert(0, str(ROOT))
import exact_geometry as eg

OUT = ROOT / 'results/future_fallback_r37'
RUN = OUT / 'visible_future_fallback_w15'
SOURCE = ROOT / 'results/policy_matrix_r36/exact/visible_exact_partial_w15_r36'
CELL, RENV, LAT, DECEL, LOOK = .75, .433, .467, 2.85, .4


def read(p):
    return json.loads(p.read_text(encoding='utf-8'))


def keys(v):
    return {(float(x[0]), float(x[1]), float(x[2])) for x in v}


def brake_line(p, v, lookahead):
    p0 = np.asarray(p, float) + np.asarray(v, float) * lookahead
    speed = float(np.linalg.norm(v))
    brake = LAT * speed + speed * speed / (2 * DECEL)
    direction = np.asarray(v, float) / speed if speed > 1e-12 else np.zeros(3)
    n = max(1, int(np.ceil(brake / .01)))
    pts = np.array([p0 + direction * brake * i / n for i in range(n + 1)])
    return p0, pts, brake


def dist_point_polyline(x, pts):
    best = 1e300
    for a, b in zip(pts[:-1], pts[1:]):
        d = b - a
        den = float(d @ d)
        t = 0. if den < 1e-18 else max(0., min(1., float((x - a) @ d) / den))
        best = min(best, float(np.linalg.norm(x - (a + t * d))))
    return best


def main():
    src = np.load(SOURCE / 'flight.npy').astype(float)
    run = np.load(RUN / 'flight.npy').astype(float)
    summary = read(RUN / 'summary.json')
    stop = summary['stop']['refusal']
    p_ref = src[305]
    v_ref = read(ROOT / 'results/temporal_alignment_r36/summary.json')['refusal']['velocity']
    future_src = src[329]
    i = int(np.argmin(np.linalg.norm(run - future_src, axis=1)))
    rep = float(np.linalg.norm(run[i] - future_src))
    actual = run[i:]
    v_future = np.asarray(stop['velocity'], float)
    free = keys(read(RUN / 'known_free_voxels.json'))
    occ = keys(read(RUN / 'occupied_voxels.json'))
    # predicted lines
    p_look, pred_look, brake_look = brake_line(p_ref, v_ref, LOOK)
    p_future, pred_future, brake_future = brake_line(future_src, v_future, 0.)
    dev_future = max(dist_point_polyline(x, pred_future) for x in actual)
    dev_look = max(dist_point_polyline(x, pred_look) for x in actual)
    rows = []
    for j in range(len(actual)):
        pts = actual[j:j + 1] if j == 0 else actual[j - 1:j + 1]
        hit = eg.capsule_hits(pts, RENV, free, occ, cell=CELL)
        rows.append(dict(frame=int(i + j), unknown=hit['unknown'], occupied=hit['occupied']))
    # sweep hit sets over whole actual stop, and predicted lines
    hit_actual = eg.capsule_hits(actual, RENV, free, occ, cell=CELL)
    hit_look = eg.capsule_hits(pred_look, RENV, free, occ, cell=CELL)
    hit_future = eg.capsule_hits(pred_future, RENV, free, occ, cell=CELL)
    bad = [r for r in rows if r['unknown'] or r['occupied']]
    out = dict(
        schema='future_state_fallback_audit_v1',
        trigger_frame=i, pose_source=future_src.tolist(), pose_run=run[i].tolist(),
        pose_reproduction_error_m=rep,
        velocity_run=v_future.tolist(), speed_run=float(np.linalg.norm(v_future)),
        execution=dict(frames=len(actual), length_m=float(np.linalg.norm(np.diff(actual, axis=0), axis=1).sum()),
                       rise_m=float(actual[-1, 2] - actual[0, 2]),
                       start=actual[0].tolist(), end=actual[-1].tolist()),
        predicted_lookahead=dict(brake_m=brake_look, start=p_look.tolist(),
                                 end=pred_look[-1].tolist(), unknown_cubes=hit_look['unknown'],
                                 occupied_cubes=hit_look['occupied'], max_dist_actual_to_line_m=dev_look),
        predicted_from_future=dict(brake_m=brake_future, start=p_future.tolist(),
                                   end=pred_future[-1].tolist(), unknown_cubes=hit_future['unknown'],
                                   occupied_cubes=hit_future['occupied'], max_dist_actual_to_line_m=dev_future),
        actual_stop_sweep=dict(unknown_cubes=hit_actual['unknown'], occupied_cubes=hit_actual['occupied']),
        coverage=dict(frames=len(rows), uncovered=len(bad), fraction=len(bad) / len(rows),
                      window=summary['stop']['window']),
        contacts=0,
    )
    (OUT / 'summary.json').write_text(json.dumps(out, indent=2), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
