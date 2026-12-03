"""Temporal alignment audit for predicted and executed stopping (r36).

r35 compared a lookahead prediction (query pose shifted by v*0.4 s) with an
immediate fixed-anchor execution.  The endpoint gap was 0.3634 m, but 0.156 m
of that is the intended lookahead displacement.  This script separates the two
questions:

Check A - immediate prediction vs immediate execution.
  Predict the certified stop from the refusal state s_t with lookahead 0 and
  compare it with the executed fixed-anchor stop from the same state.

Check B - lookahead prediction vs the counterfactual future state.
  The exact-partial arm continues from s_t (unknown admitted, no refusal).
  Take its state 24 ticks (0.4 s) later and compare it with the query pose
  p_ref + v*0.4; then predict the stop from the actual future state and compare
  the two predicted lines.  This tests whether the lookahead pose is a faithful
  stand-in for the state the vehicle actually reaches.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
sys.path.insert(0, str(PAPER))
from compare_stop_sweep_r35 import (  # noqa: E402
    CELL, DECEL, HALF, LATENCY, RENV, EPS, hit_cells, dist_to_polyline,
)

OUT = ROOT / 'results/temporal_alignment_r36'
EXACT = ROOT / 'results/exact_branch_r35/visible_exact_la04_w15_r35'
PARTIAL = ROOT / 'results/policy_matrix_r36/exact/visible_exact_partial_w15_r36'
RADIUS_KEYS = [('r_env', RENV), ('r_env_eps', RENV + EPS)]
LOOKAHEAD = .4


def load_case(case):
    pos = np.load(case / 'flight.npy').astype(float)
    summary = json.loads((case / 'summary.json').read_text())
    refusal = next(e for e in summary['events'] if e['kind'] == 'stop_entered')
    p_ref = np.asarray(refusal['position'], float)
    v_ref = np.asarray(refusal['velocity'], float)
    idx = int(np.argmin(np.linalg.norm(pos - p_ref, axis=1)))
    assert np.linalg.norm(pos[idx] - p_ref) < 1e-4
    return pos, None, p_ref, v_ref, idx


def brake_line(p, v, lookahead):
    p0 = p + v * lookahead
    speed = float(np.linalg.norm(v))
    brake = LATENCY * speed + speed * speed / (2. * DECEL)
    direction = v / speed if speed > 1e-9 else np.zeros(3)
    stations = max(1, int(np.ceil(brake / .02)))
    pts = np.array([p0 + direction * (brake * i / stations)
                    for i in range(stations + 1)])
    return p0, pts, brake


def compare(pred, actual, free, occ):
    dev = np.array([dist_to_polyline(x, pred) for x in actual])
    row = dict(
        prediction=dict(length_m=float(np.linalg.norm(np.diff(pred, axis=0), axis=1).sum()),
                        start=pred[0].tolist(), end=pred[-1].tolist(),
                        end_to_actual_end_m=float(np.linalg.norm(actual[-1] - pred[-1])),
                        rise_m=float(pred[-1, 2] - pred[0, 2]),
                        stations=len(pred)),
        execution=dict(length_m=float(np.linalg.norm(np.diff(actual, axis=0), axis=1).sum()),
                       start=actual[0].tolist(), end=actual[-1].tolist(),
                       rise_m=float(actual[-1, 2] - actual[0, 2]),
                       max_distance_to_prediction_m=float(dev.max()),
                       final_distance_to_prediction_m=float(dev[-1]),
                       mean_distance_to_prediction_m=float(dev.mean())),
    )
    for key, radius in RADIUS_KEYS:
        ps = hit_cells(pred, radius, free, occ)
        es = hit_cells(actual, radius, free, occ)
        pk = {c for c, lab in ps.items() if lab == 'unknown'}
        ek = {c for c, lab in es.items() if lab == 'unknown'}
        row[key] = dict(radius_m=radius, predicted_unknown=len(pk),
                        executed_unknown=len(ek), intersection=len(pk & ek),
                        executed_only=sorted([list(c) for c in (ek - pk)]),
                        predicted_only=sorted([list(c) for c in (pk - ek)])
                        )
    return row


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    pos, vel, p_ref, v_ref, idx = load_case(EXACT)
    free = {tuple(p) for p in json.loads((EXACT / 'known_free_voxels.json').read_text())}
    occ = {tuple(p) for p in json.loads((EXACT / 'occupied_voxels.json').read_text())}
    actual = pos[idx:]
    # Check A: immediate query from s_t.
    p0, pred, brake = brake_line(p_ref, v_ref, 0.)
    row = dict(
        schema='temporal_alignment_predicted_executed_v1',
        refusal=dict(index=idx, position=p_ref.tolist(), velocity=v_ref.tolist(),
                     speed_m_s=float(np.linalg.norm(v_ref))),
        brake_m=brake,
        check_A_immediate=dict(query_pose=p0.tolist(), **compare(pred, actual, free, occ)),
        check_B_lookahead=None,
    )
    # Check B: use the exact-partial arm as the counterfactual continuation.
    if (PARTIAL / 'flight.npy').exists():
        pos2 = np.load(PARTIAL / 'flight.npy').astype(float)
        idx2 = int(np.argmin(np.linalg.norm(pos2 - p_ref, axis=1)))
        assert np.linalg.norm(pos2[idx2] - p_ref) < 1e-4
        future = pos2[idx2 + 24]
        p_look = p_ref + v_ref * LOOKAHEAD
        speed = float(np.linalg.norm(v_ref))
        vhat = v_ref / speed
        delta = future - p_ref
        along = float(delta @ vhat)
        lateral = float(np.linalg.norm(delta - along * vhat))
        pose_error = float(np.linalg.norm(future - p_look))
        # Same frozen refusal map for both query poses, so only the anchor moves.
        _, pred_look, brake_look = brake_line(p_ref, v_ref, LOOKAHEAD)
        _, pred_future, brake_future = brake_line(future, v_ref, 0.)
        b = dict(
            query_pose_lookahead=p_look.tolist(),
            actual_future_pose=future.tolist(),
            frame_offset=24, time_offset_s=.4,
            pose_error_m=pose_error,
            along_travel_m=along, lateral_travel_m=lateral,
            expected_lookahead_m=speed * LOOKAHEAD,
            prediction_endpoint_difference_m=float(
                np.linalg.norm(pred_look[-1] - pred_future[-1])),
            predicted_lookahead=dict(brake_m=brake_look,
                                     end=pred_look[-1].tolist()),
            predicted_from_future=dict(brake_m=brake_future,
                                       end=pred_future[-1].tolist()),
        )
        for key, radius in RADIUS_KEYS:
            ps = hit_cells(pred_look, radius, free, occ)
            fs = hit_cells(pred_future, radius, free, occ)
            pk = {c for c, lab in ps.items() if lab == 'unknown'}
            fk = {c for c, lab in fs.items() if lab == 'unknown'}
            b[key] = dict(radius_m=radius,
                          lookahead_predicted_unknown=len(pk),
                          future_predicted_unknown=len(fk),
                          intersection=len(pk & fk),
                          lookahead_only=sorted([list(c) for c in (pk - fk)]),
                          future_only=sorted([list(c) for c in (fk - pk)])
                          )
        row['check_B_lookahead'] = b
    (OUT / 'summary.json').write_text(json.dumps(row, indent=2), encoding='utf-8')
    print(json.dumps(row, indent=2))


if __name__ == '__main__':
    main()
