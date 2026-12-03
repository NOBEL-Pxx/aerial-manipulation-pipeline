"""Quantify the late-strict geometry branch (r37).

Both arms share every input and every decision before sample 450. At 450 the
unknown policy becomes strict for both, and only the geometric predicate changes:
the 3x3x3 block sees 267 unknown cells, the exact capsule sees 0. The centre
arm stops there; the exact arm continues and stops at the barrier. This script
reports the matched decision state, progress, contacts, stop acceptance and
known-free stop coverage, using the same coverage function as r36.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
PAPER = ROOT / 'r3_collision_inject_20261115'
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(PAPER))
from exact_geometry import capsule_hits  # noqa: E402

OUT = ROOT / 'results/geometry_branch_r37'
RADIUS = .4330
LATENCY = .467
DECEL = 2.85
CELL = .75
DT = 1. / 60.
ARMS = {
    'centre': OUT / 'centre/visible_centre_late_strict_r37',
    'exact': OUT / 'exact/visible_exact_late_strict_r37',
}


def coverage(case, idx, free, occ):
    pos = np.load(case / 'flight.npy').astype(float)
    frames = min(900, len(pos) - idx)
    ok = 0
    total_unknown = 0
    total_occupied = 0
    for i in range(idx, idx + frames):
        p = pos[i]
        v = (pos[i + 1] - pos[i]) / DT if i + 1 < len(pos) else np.zeros(3)
        speed = float(np.linalg.norm(v))
        brake = LATENCY * speed + speed * speed / (2. * DECEL)
        direction = v / speed if speed > 1e-9 else np.zeros(3)
        stations = max(1, int(np.ceil(brake / .02)))
        pts = np.array([p + direction * (brake * k / stations)
                        for k in range(stations + 1)])
        r = capsule_hits(pts, RADIUS, free, occ, cell=CELL)
        total_unknown += int(r['unknown'])
        total_occupied += int(r['occupied'])
        if r['unknown'] == 0 and r['occupied'] == 0:
            ok += 1
    return dict(frames=frames, known_free_frames=ok, all_known_free=(ok == frames),
                total_unknown_cells=total_unknown, total_occupied_cells=total_occupied)


def row(case):
    summary = json.loads((case / 'summary.json').read_text())
    ev = [json.loads(x) for x in (case / 'evidence.jsonl').read_text().splitlines()]
    strict = [e for e in ev if e.get('kind') == 'prospective_check'
              and int(e.get('sample', -1)) == 450][0]
    start = [e for e in ev if e.get('kind') == 'prospective_check'
             and int(e.get('sample', -1)) == 306][0]
    flight = np.load(case / 'flight.npy').astype(float)
    refusal = summary['stop']['refusal']
    rp = np.asarray(refusal['position'], float)
    ridx = int(np.argmin(np.linalg.norm(flight - rp, axis=1)))
    progress = float(np.linalg.norm((rp - np.asarray(start['position']))[:2]))
    contact = json.loads((case / 'contact_probe.json').read_text())
    window = summary['stop']['window']
    free = {tuple(float(x) for x in p)
            for p in json.loads((case / 'known_free_voxels.json').read_text())}
    occ = {tuple(float(x) for x in p)
           for p in json.loads((case / 'occupied_voxels.json').read_text())}
    cov = coverage(case, ridx, free, occ)
    return dict(
        strict_decision=dict(sample=450, position=strict['position'],
                             speed_m_s=strict['speed_m_s'],
                             verdict=strict['verdict'],
                             unknown_cells=strict['unknown_cells'],
                             occupied_cells=strict['occupied_cells'],
                             cells=strict['cells'],
                             map_verdict=strict['map_verdict']),
        stop=dict(sample=ridx, position=refusal['position'],
                  progress_from_first_query_m=progress,
                  min_clearance_m=summary['obstacle_min_center_clearance_m'],
                  contacts=len(contact.get('events', [])) if isinstance(contact.get('events'), list)
                  else int(contact.get('events', 0)),
                  stop_accepted=bool(window.get('speed_end_m_s', 1) <= .02
                                     and window.get('anchor_error_end_m', 1) <= .05),
                  speed_end_m_s=window.get('speed_end_m_s'),
                  anchor_error_m=window.get('anchor_error_end_m'),
                  coverage=cov,
                  outcome=summary['result']),
    )


def main():
    rows = {k: row(v) for k, v in ARMS.items()}
    doc = dict(schema='geometry_only_late_strict_branch_v1',
               common_history='both arms identical through sample 426; strict unknown veto starts at 450',
               changed_factor='3x3x3 centre block vs exact closed capsule-AABB',
               rows=rows,
               note='late-strict is a controlled switch at one decision state, not a strict mission from takeoff; '
                    'a strict gate refuses at sample 306 on both geometries and never reaches this state')
    (OUT / 'summary.json').write_text(json.dumps(doc, indent=2), encoding='utf-8')
    print(json.dumps(doc, indent=2))


if __name__ == '__main__':
    main()
