"""Unified physical and evidence acceptance for the four r36 gate arms.

The r35 Table XIII gave the deployed centre arm only "barrier halt" and the
exact arm a 15 s window.  This script puts every arm on one result vector:

    (horizontal progress to refusal, contact events, stop accepted,
     known-free stop-sweep coverage, terminal anchor error)

`stop accepted` uses the recorded 15 s window (speed <= 0.02 m/s and anchor
error <= 0.05 m).  `known-free coverage` checks, for each of the 900 frames in
the stop window, whether the exact stop sweep from that frame is contained in
the final known-free map.  The final map is the most informed map in the run,
so a failure there cannot be blamed on missing later observations.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
PAPER = ROOT / 'r3_collision_inject_20261115'
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(PAPER))
from exact_geometry import capsule_hits  # noqa: E402

OUT = ROOT / 'results/branch_acceptance_r36'
RADIUS = .4330
LATENCY = .467
DECEL = 2.85
CELL = .75
DT = 1. / 60.

ARMS = {
    'centre_partial': dict(
        path=ROOT / 'results/policy_matrix_r36/centre/visible_centre_partial_w15_r36',
        label='Centre 3x3x3 / partial evidence'),
    'exact_partial': dict(
        path=ROOT / 'results/policy_matrix_r36/exact/visible_exact_partial_w15_r36',
        label='Exact capsule-AABB / partial evidence'),
    'centre_strict': dict(
        path=ROOT / 'results/closed_loop_20261121/visible_containment_la04_w15',
        label='Centre 3x3x3 / strict known-free'),
    'exact_strict': dict(
        path=ROOT / 'results/exact_branch_r35/visible_exact_la04_w15_r35',
        label='Exact capsule-AABB / strict known-free'),
}


def coverage(case, idx, free, occ):
    pos = np.load(case / 'flight.npy').astype(float)
    frames = min(900, len(pos) - idx)
    ok = 0
    total_unknown = 0
    for i in range(idx, idx + frames):
        p = pos[i]
        if i + 1 < len(pos):
            v = (pos[i + 1] - pos[i]) / DT
        else:
            v = np.zeros(3)
        speed = float(np.linalg.norm(v))
        brake = LATENCY * speed + speed * speed / (2. * DECEL)
        direction = v / speed if speed > 1e-9 else np.zeros(3)
        stations = max(1, int(np.ceil(brake / .02)))
        pts = np.array([p + direction * (brake * k / stations)
                        for k in range(stations + 1)])
        r = capsule_hits(pts, RADIUS, free, occ, cell=CELL)
        total_unknown += int(r['unknown'])
        if r['unknown'] == 0 and r['occupied'] == 0:
            ok += 1
    return dict(frames=frames, known_free_frames=ok,
                all_known_free=(ok == frames),
                total_unknown_cells=total_unknown)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = {}
    for name, spec in ARMS.items():
        case = spec['path']
        summary = json.loads((case / 'summary.json').read_text())
        flight = np.load(case / 'flight.npy').astype(float)
        q = next(json.loads(x) for x in (case / 'evidence.jsonl').read_text().splitlines()
                 if json.loads(x).get('kind') == 'guarded_query')
        refusal = summary.get('stop', {}).get('refusal') or {}
        if refusal:
            rp = np.asarray(refusal['position'], float)
            ridx = int(np.argmin(np.linalg.norm(flight - rp, axis=1)))
            progress = float(np.linalg.norm((rp - np.asarray(q['position']))[:2]))
        else:
            ridx = None
            progress = 0.0
        contact = json.loads((case / 'contact_probe.json').read_text())
        window = summary.get('stop', {}).get('window') or {}
        accepted = bool(window) and (
            window.get('speed_end_m_s', 1.) <= .02
            and window.get('anchor_error_end_m', 1.) <= .05)
        free = {tuple(float(x) for x in p)
                for p in json.loads((case / 'known_free_voxels.json').read_text())}
        occ = {tuple(float(x) for x in p)
               for p in json.loads((case / 'occupied_voxels.json').read_text())}
        cov = None
        if ridx is not None:
            cov = coverage(case, ridx, free, occ)
        rows[name] = dict(
            label=spec['label'],
            first_state=dict(position=q['position'], velocity=q['velocity'],
                             verdict=q.get('verdict'), unknown=q.get('unknown')),
            progress_m=progress,
            contacts=len(contact.get('events', [])) if isinstance(contact.get('events', []), list)
            else int(contact.get('events', 0)),
            stop_accepted=accepted,
            terminal_error_m=window.get('anchor_error_end_m'),
            speed_end_m_s=window.get('speed_end_m_s'),
            known_free_coverage=cov,
            outcome=summary.get('result'),
            min_clearance_m=summary.get('obstacle_min_center_clearance_m'),
        )
    row = dict(schema='gate_arm_acceptance_v1', arms=rows)
    (OUT / 'summary.json').write_text(json.dumps(row, indent=2), encoding='utf-8')
    print(json.dumps(row, indent=2))


if __name__ == '__main__':
    main()
