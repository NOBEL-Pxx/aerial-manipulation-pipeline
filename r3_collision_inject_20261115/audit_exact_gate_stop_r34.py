"""Audit the stop actually executed by the r33 exact-gate flight.

The 15 s window is a physical acceptance test.  It is not a CertifiedStop in
the formal contract unless the executed body sweep is covered by known-free
evidence.  This script freezes the map saved at the end of the exact-gate run
(no further sensing occurs after the refusal), reconstructs the predicted stop
line the gate queried, and tests both that line and the executed trajectory
with the same closed capsule--AABB predicate.
"""
from pathlib import Path
import json
import sys

import numpy as np

PAPER = Path(__file__).resolve().parent
sys.path.insert(0, str(PAPER))
from exact_geometry import capsule_hits, candidate_centres, polyline_box_distance

ROOT = PAPER.parent
CASE = ROOT / 'results/exact_gate_r33/visible_exact_la04_w15b'
OUT = ROOT / 'results/exact_gate_audit_r34'
RENV = .4330
EPS = .208
CELL = .75
LATENCY = .467
DECEL = 2.85
LOOKAHEAD = .4


def load_map():
    free = {tuple(p) for p in json.loads((CASE / 'known_free_voxels.json').read_text())}
    occ = {tuple(p) for p in json.loads((CASE / 'occupied_voxels.json').read_text())}
    return free, occ


def hits(points, radius, free, occ):
    return capsule_hits(np.asarray(points, float), radius, free, occ, cell=CELL)


def list_unknown(points, radius, free, occ):
    pts = np.asarray(points, float)
    centres = candidate_centres(pts, radius, cell=CELL)
    half = CELL / 2
    out = []
    for c in centres:
        key = (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))
        if key in free and key not in occ:
            continue
        lo = c * CELL - half
        hi = c * CELL + half
        if polyline_box_distance(pts, lo, hi) <= radius + 1e-9:
            out.append(dict(centre=[float(x) for x in key],
                            label='occupied' if key in occ else 'unknown'))
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    free, occ = load_map()
    g = [json.loads(x) for x in (CASE / 'global_frames.jsonl').read_text().splitlines()]
    pos = np.asarray([r['position'] for r in g], float)
    vel = np.asarray([r['velocity'] for r in g], float)
    summary = json.loads((CASE / 'summary.json').read_text())
    refusal = next(e for e in summary['events'] if e['kind'] == 'stop_entered')
    win = next(e for e in summary['events'] if e['kind'] == 'certified_stop_window')
    # Segment 306 is one-based; the logged refusal pose is the nearest frame.
    p_ref = np.asarray(refusal['position'], float)
    v_ref = np.asarray(refusal['velocity'], float)
    idx = int(np.argmin(np.linalg.norm(pos - p_ref, axis=1)))
    p_idx = pos[idx]
    assert np.linalg.norm(p_idx - p_ref) < 1e-9, (idx, p_idx, p_ref)

    # Predicted stop line the gate asked about: pose shifted by v*L, then a
    # straight braking line of length latency*v + v^2/(2a), stations every 2 cm.
    speed = float(np.linalg.norm(v_ref))
    p = p_ref + v_ref * LOOKAHEAD
    brake = LATENCY * speed + speed * speed / (2 * DECEL)
    direction = v_ref / speed if speed > 1e-9 else np.zeros(3)
    stations = max(1, int(np.ceil(brake / .02)))
    pred = np.array([p + direction * (brake * i / stations) for i in range(stations + 1)])

    # Executed trajectory from refusal to the end of the 15 s window.
    actual = pos[idx:]
    actual_rel = actual - actual[0]
    path_len = float(np.linalg.norm(np.diff(actual, axis=0), axis=1).sum())

    row = dict(
        schema='exact_gate_stop_audit_v1',
        case=str(CASE.relative_to(ROOT)),
        refusal_index=idx,
        refusal_frame_global=int(g[idx]['frame']),
        refusal_position=p_ref.tolist(),
        refusal_speed_m_s=speed,
        predicted_stop=dict(lookahead_s=LOOKAHEAD, brake_m=brake,
                            stations=len(pred), points=pred.tolist()),
        actual=dict(frames=len(actual), path_length_m=path_len,
                    max_excursion_m=float(np.max(np.linalg.norm(actual_rel, axis=1))),
                    final_position=actual[-1].tolist(),
                    final_speed_m_s=float(np.linalg.norm(vel[-1]))),
        map=dict(known_free=len(free), occupied=len(occ), cell_m=CELL),
        audit={},
    )

    for key, radius in [('r_env', RENV), ('r_env_eps', RENV + EPS)]:
        pred_hit = hits(pred, radius, free, occ)
        actual_hit = hits(actual, radius, free, occ)
        # Framewise body-ball test: one interval per consecutive pair.
        per_frame = 0
        first_frame = None
        for i in range(len(actual) - 1):
            h = hits(actual[i:i + 2], radius, free, occ)
            if h['unknown'] or h['occupied']:
                per_frame += 1
                if first_frame is None:
                    first_frame = idx + i
        row['audit'][key] = dict(
            radius_m=radius,
            predicted=pred_hit,
            actual=actual_hit,
            framewise_failures=per_frame,
            framewise_total=max(0, len(actual) - 1),
            first_failing_frame=first_frame,
            unknown_cells=list_unknown(actual, radius, free, occ),
        )

    (OUT / 'summary.json').write_text(json.dumps(row, indent=2), encoding='utf-8')
    print(json.dumps(row, indent=2))


if __name__ == '__main__':
    main()
