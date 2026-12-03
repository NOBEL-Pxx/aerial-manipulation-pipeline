"""Two geometric checks the r35 tables did not state explicitly (r36).

1. Unknown-cell set inclusion is not continuous sweep inclusion.
   r35 reported 14 executed unknown cubes inside 22 predicted unknown cubes at
   the expanded radius.  This script computes the sampled two-sided Hausdorff
   distance between the predicted and executed stopping polylines, so the
   continuous containment question is answered rather than inferred from a
   discrete set relation.

2. The 0.25 m unknown-shell erosion removes almost all of a 0.75 m cube.
   The volume ratio is computed here and paired with the refusal counts.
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
    CASE, LOOKAHEAD, LATENCY, DECEL, RENV, EPS, dist_to_polyline,
)

OUT = ROOT / 'results/containment_r36'
R35 = ROOT / 'results/exact_gate_audit_r35/summary.json'
TEMP = ROOT / 'results/temporal_alignment_r36/summary.json'
RES = ROOT / 'results/continuous_volume_r35/resolution.json'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    r35 = json.loads(R35.read_text())
    temp = json.loads(TEMP.read_text())
    # Rebuild both polylines exactly as r35 did.
    g = [json.loads(x) for x in (CASE / 'global_frames.jsonl').read_text().splitlines()]
    pos = np.asarray([r['position'] for r in g], float)
    p_ref = np.asarray(temp['refusal']['position'], float)
    v_ref = np.asarray(temp['refusal']['velocity'], float)
    idx = int(np.argmin(np.linalg.norm(pos - p_ref, axis=1)))
    speed = float(np.linalg.norm(v_ref))
    brake = LATENCY * speed + speed * speed / (2. * DECEL)
    direction = v_ref / speed
    stations = max(1, int(np.ceil(brake / .02)))
    pred = np.array([p_ref + v_ref * LOOKAHEAD
                     + direction * (brake * i / stations) for i in range(stations + 1)])
    actual = pos[idx:]
    exec_to_pred = float(max(dist_to_polyline(x, pred) for x in actual))
    pred_to_exec = float(max(dist_to_polyline(x, actual) for x in pred))
    hausdorff = max(exec_to_pred, pred_to_exec)

    aud = r35['audit']['r_env_eps']
    row = dict(
        schema='containment_and_erosion_v1',
        discrete_set=dict(
            predicted_unknown=aud['predicted_unknown'],
            executed_unknown=aud['executed_unknown'],
            intersection=aud['intersection'],
            executed_only=aud['missed_by_prediction'],
            predicted_only=aud['predicted_only'],
            executed_set_subset_predicted=(len(aud['missed_by_prediction']) == 0),
        ),
        continuous_swept_volume=dict(
            sample_rate_hz=60,
            executed_to_predicted_sup_m=exec_to_pred,
            predicted_to_executed_sup_m=pred_to_exec,
            sampled_hausdorff_m=hausdorff,
            contains_executed=(hausdorff <= 0.0),
            note='a positive sampled supremum refutes continuous containment; '
                 'sampling at 60 Hz is a lower bound on the continuous supremum'),
        immediate_aligned=dict(
            sup_m=temp['check_A_immediate']['execution']['max_distance_to_prediction_m'],
            predicted_unknown=temp['check_A_immediate']['r_env']['predicted_unknown'],
            executed_unknown=temp['check_A_immediate']['r_env']['executed_unknown'],
            intersection=temp['check_A_immediate']['r_env']['intersection'],
            note='with the same temporal anchor the executed path lies on the predicted line'),
        erosion=dict(
            cell_m=.75, shell_m=.25, core_side_m=.75 - 2 * .25,
            core_volume_fraction=(.75 - 2 * .25) ** 3 / .75 ** 3,
            excluded_volume_fraction=1. - (.75 - 2 * .25) ** 3 / .75 ** 3,
            refusals={k: v for k, v in
                      json.loads(RES.read_text())['erosion_refusals'].items()},
        ),
        wording=('396 historical refusals become non-refusals under the specified '
                 '0.25 m unknown-boundary erosion; the experiment does not establish '
                 'that additional sensing could certify those regions.'),
    )
    (OUT / 'summary.json').write_text(json.dumps(row, indent=2), encoding='utf-8')
    print(json.dumps(row, indent=2))


if __name__ == '__main__':
    main()
