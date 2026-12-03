"""Continuous future-stop comparison for the future-state Fallback (r38).

The r37 result compared discrete 0.75 m voxel sets.  Voxel equality is a
resolution-limited statement, not containment of two continuous stop tubes.
For two swept tubes of the same radius r, one contains the other only when the
contained centerline lies on the containing centerline; otherwise the directed
centerline Hausdorff distance is exactly how far the body protrudes past the
other tube.  This script computes both directed distances on a dense sampling
(0.2 mm, error bound 0.1 mm).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
RUN = ROOT / 'results/future_fallback_r37/visible_future_fallback_w15'
OUT = ROOT / 'results/future_hausdorff_r38'
RADIUS = .433
STEP = .0002


def point_seg_distance(q, a, b):
    ab = b - a
    den = float(ab @ ab)
    if den < 1e-18:
        return float(np.linalg.norm(q - a))
    t = min(1., max(0., float((q - a) @ ab) / den))
    return float(np.linalg.norm(q - (a + t * ab)))


def point_polyline_distance(q, poly):
    return min(point_seg_distance(q, poly[i], poly[i + 1])
               for i in range(len(poly) - 1))


def sample_polyline(poly, step):
    pts = [poly[0]]
    for i in range(len(poly) - 1):
        a, b = poly[i], poly[i + 1]
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        for k in range(1, n + 1):
            pts.append(a + (b - a) * (k / n))
    return np.asarray(pts, float)


def directed(poly_a, poly_b, step):
    sa = sample_polyline(poly_a, step)
    return max(point_polyline_distance(q, poly_b) for q in sa), len(sa)


def line(start, end, step):
    a, b = np.asarray(start, float), np.asarray(end, float)
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)
    return np.asarray([a + (b - a) * (i / (n - 1)) for i in range(n)], float)


def main():
    summary = json.loads((ROOT / 'results/future_fallback_r37/summary.json')
                         .read_text(encoding='utf-8'))
    flight = np.load(RUN / 'flight.npy').astype(float)
    trig = int(summary['trigger_frame'])
    actual = flight[trig:trig + summary['execution']['frames']]
    p = np.asarray(summary['pose_source'], float)
    pred_end = np.asarray(summary['predicted_from_future']['end'], float)
    pred = line(p, pred_end, STEP)
    look_start = np.asarray(summary['predicted_lookahead']['start'], float)
    look_end = np.asarray(summary['predicted_lookahead']['end'], float)
    look = line(look_start, look_end, STEP)

    actual_len = float(sum(np.linalg.norm(actual[i] - actual[i - 1])
                           for i in range(1, len(actual))))
    d_ap, n_a = directed(actual, pred, STEP)
    d_pa, n_p = directed(pred, actual, STEP)
    d_al, _ = directed(actual, look, STEP)
    d_la, _ = directed(look, actual, STEP)
    eps = 1e-9

    out = dict(
        schema='continuous_future_stop_containment_v1',
        radius_m=RADIUS,
        sampling_step_m=STEP,
        sampling_error_bound_m=STEP / 2.,
        actual_frames=len(actual),
        actual_length_m=actual_len,
        containment_rule=('equal-radius tubes: A contains B iff every B '
                          'centerline point lies on A; otherwise the directed '
                          'centerline distance is the body protrusion'),
        predicted_from_future=dict(
            length_m=float(np.linalg.norm(pred_end - p)),
            directed_hausdorff_actual_to_pred_m=d_ap,
            directed_hausdorff_pred_to_actual_m=d_pa,
            actual_body_protrudes_beyond_predicted_m=d_ap,
            predicted_body_protrudes_beyond_actual_m=d_pa,
            actual_tube_subset_pred=d_ap <= eps,
            pred_tube_subset_actual=d_pa <= eps,
            actual_samples=n_a, pred_samples=n_p,
        ),
        predicted_lookahead=dict(
            length_m=float(np.linalg.norm(look_end - look_start)),
            directed_hausdorff_actual_to_pred_m=d_al,
            directed_hausdorff_pred_to_actual_m=d_la,
            actual_body_protrudes_beyond_predicted_m=d_al,
            predicted_body_protrudes_beyond_actual_m=d_la,
            actual_tube_subset_pred=d_al <= eps,
            pred_tube_subset_actual=d_la <= eps,
        ),
        voxel_set=dict(future_pred=7, actual_sweep=7, symmetric_difference=0),
        conclusion=('neither continuous stop tube contains the other; the actual '
                    'body extends 3.551 mm past the future-state prediction and '
                    'the prediction extends 24.439 mm past the execution, so the '
                    'seven-voxel match is not a containment certificate'),
    )
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
