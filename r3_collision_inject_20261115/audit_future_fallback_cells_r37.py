"""Cell-set comparison for the same-state lookahead and real future fallback."""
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
CELL, R = .75, .433


def unknown_cells(points, free, occ):
    pts = np.asarray(points, float)
    centres = eg.candidate_centres(pts, R, cell=CELL)
    cells = set()
    half = CELL / 2
    for c in centres:
        key = (float(c[0] * CELL), float(c[1] * CELL), float(c[2] * CELL))
        if key in free and key not in occ:
            continue
        if eg.polyline_box_distance(pts, c * CELL - half, c * CELL + half) <= R + 1e-9:
            if key not in occ:
                cells.add(key)
    return cells


def main():
    a = json.loads((OUT / 'summary.json').read_text())
    run = np.load(RUN / 'flight.npy').astype(float)
    i = a['trigger_frame']
    actual = run[i:]
    free = {(float(x[0]), float(x[1]), float(x[2])) for x in json.loads((RUN / 'known_free_voxels.json').read_text())}
    occ = {(float(x[0]), float(x[1]), float(x[2])) for x in json.loads((RUN / 'occupied_voxels.json').read_text())}
    future = np.asarray(a['pose_source'], float)
    v = np.asarray(a['velocity_run'], float)
    speed, brake = float(np.linalg.norm(v)), 0.043702787263287246
    vhat = v / speed
    n = 10
    pred = np.array([future + vhat * brake * k / n for k in range(n + 1)])
    p_look = np.array([-1.2513746241893388e-06, -4.156463182880543e-06, 8.099459075927735])
    v_ref = np.array([-1.210069331136765e-05, -1.5561854525003582e-06, 0.39005613327026367])
    sp = float(np.linalg.norm(v_ref))
    line = np.array([p_look + v_ref / sp * 0.20884810682642352 * k / 12 for k in range(13)])
    sets = dict(actual=unknown_cells(actual, free, occ),
                lookahead=unknown_cells(line, free, occ),
                future_pred=unknown_cells(pred, free, occ))
    A, L, F = sets['actual'], sets['lookahead'], sets['future_pred']
    out = dict(
        schema='future_state_stop_cell_sets_v1',
        counts={k: len(v) for k, v in sets.items()},
        actual_vs_lookahead=dict(intersection=len(A & L), actual_only=sorted(list(x) for x in A - L),
                                 lookahead_only=sorted(list(x) for x in L - A)),
        actual_vs_future_pred=dict(intersection=len(A & F), actual_only=sorted(list(x) for x in A - F),
                                   future_pred_only=sorted(list(x) for x in F - A),
                                   hausdorff_symmetric_difference=len(A ^ F)),
    )
    (OUT / 'cell_sets.json').write_text(json.dumps(out, indent=2), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
