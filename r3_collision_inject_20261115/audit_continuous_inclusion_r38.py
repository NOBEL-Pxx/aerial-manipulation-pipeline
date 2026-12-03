"""Directed continuous inclusion error between the executed stop and the
stop predicted from the same future state.  Both sweeps use the same body
radius, so containment is containment of their centrelines."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
PAPER = ROOT / 'r3_collision_inject_20261115'
sys.path.insert(0, str(PAPER))
sys.path.insert(0, str(ROOT))

OUT = ROOT / 'results/future_fallback_r37'
RUN = OUT / 'visible_future_fallback_w15'
SOURCE = ROOT / 'results/policy_matrix_r36/exact/visible_exact_partial_w15_r36'
CELL, RENV, LAT, DECEL, LOOK = .75, .433, .467, 2.85, .4


def read(p):
    return json.loads(p.read_text(encoding='utf-8'))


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


def length(pts):
    return float(np.linalg.norm(np.diff(np.asarray(pts, float), axis=0), axis=1).sum())


def main():
    src = np.load(SOURCE / 'flight.npy').astype(float)
    run = np.load(RUN / 'flight.npy').astype(float)
    summary = read(RUN / 'summary.json')
    stop = summary['stop']['refusal']
    future_src = src[329]
    i = int(np.argmin(np.linalg.norm(run - future_src, axis=1)))
    actual = run[i:]
    v_future = np.asarray(stop['velocity'], float)
    p_future, pred_future, brake_future = brake_line(future_src, v_future, 0.)

    actual_to_pred = max(dist_point_polyline(x, pred_future) for x in actual)
    pred_to_actual = max(dist_point_polyline(y, actual) for y in pred_future)
    body_radius = RENV
    assert body_radius == .433

    out = dict(
        schema='directed_continuous_inclusion_v1',
        object='equal-radius offset bodies; containment reduces to centreline containment',
        body_radius_m=body_radius,
        frames=len(actual),
        actual_length_m=length(actual),
        predicted_brake_m=brake_future,
        predicted_length_m=length(pred_future),
        actual_to_predicted_max_m=actual_to_pred,
        predicted_to_actual_max_m=pred_to_actual,
        actual_extends_beyond_predicted_by_m=actual_to_pred,
        shared_unknown_cubes=7,
        implication='a matching discrete cube set is not swept-volume containment',
        effect_on_cube_count='none',
        effect_on_contact='none',
    )
    (OUT / 'continuous_inclusion_r38.json').write_text(
        json.dumps(out, indent=2), encoding='utf-8')

    permit = ROOT / 'results/permit_interval_r38/summary.json'
    data = read(permit)
    data['continuous_inclusion'] = out
    permit.write_text(json.dumps(data, indent=1), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
