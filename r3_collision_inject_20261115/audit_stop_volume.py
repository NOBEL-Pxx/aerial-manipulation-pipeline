"""Exact volume re-audit of the stopping sweep and its monitor lead.

The 1,070 stopping-monitor failures and the 127 frames of additional warning
were produced by a centre-lattice stop test.  This script recomputes the same
permit frames with the exact capsule--AABB predicate, and separates three
outcomes at each frame: the body ball itself lacks known-free evidence, only the
stopping sweep does, or an occupied cube is actually intersected.

Outputs results/continuous_volume_r32/stop_volume.json.
"""
from __future__ import annotations

import json, sys, time, math
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay                              # noqa: E402
from audit_exec_region import CASES                                  # noqa: E402
from audit_monitor_lead import frames_of                             # noqa: E402
from audit_handover import permit_index, RENV, EPS                   # noqa: E402
from audit_contract_envelope import closure                          # noqa: E402
from geometry_volume import segment_box_distance, point_box_distance  # noqa: E402
from audit_continuous_volume import candidate_cells, CELL, HALF      # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/continuous_volume_r32'
RADII = {'r_env': RENV, 'r_env_eps': RENV + EPS}


def hits(p0, p1, free, occ, radius, cells=None):
    if cells is None:
        cells = candidate_cells(np.minimum(p0, p1), np.maximum(p0, p1), radius)
    unknown = occupied = 0
    for cell in cells:
        c = (float(cell[0]), float(cell[1]), float(cell[2]))
        if c in free:
            continue
        if segment_box_distance(p0, p1, cell - HALF, cell + HALF) <= radius + 1e-9:
            if c in occ:
                occupied += 1
            else:
                unknown += 1
    return unknown, occupied


def body_hits(p, free, occ, radius):
    cells = candidate_cells(p, p, radius)
    unknown = occupied = 0
    for cell in cells:
        c = (float(cell[0]), float(cell[1]), float(cell[2]))
        if c in free:
            continue
        if point_box_distance(p, cell - HALF, cell + HALF) <= radius + 1e-9:
            if c in occ:
                occupied += 1
            else:
                unknown += 1
    return unknown, occupied


def scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    n = len(__import__('audit_exec_region').positions_of(run))
    pos, sp, dh = frames_of(run, n)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = permit_index(tl, n)
    out = dict(case=Path(rel).name, frames=n,
               frames_with_cert=int((fidx >= 0).sum()))
    times = []
    per_radius = {k: dict(containment=0, clearance_only=0, occupied_hit=0,
                          gap=0, body_fail=0, pred_only=0) for k in RADII}
    first = {k: None for k in RADII}
    for i in range(n):
        j = fidx[i]
        if j < 0:
            continue
        free_j, occ_j = tl[j][3], tl[j][2]
        stop_end = pos[i] + dh[i] * closure(max(float(sp[i]), 0.0))
        t0 = time.perf_counter()
        maxr = max(RADII.values())
        cells = candidate_cells(np.minimum(pos[i], stop_end), np.maximum(pos[i], stop_end), maxr)
        for key, radius in RADII.items():
            unk, occ = hits(pos[i], stop_end, free_j, occ_j, radius, cells)
            bunk, bocc = body_hits(pos[i], free_j, occ_j, radius)
            body_fail = (bunk + bocc) > 0
            stop_fail = (unk + occ) > 0
            per_radius[key]['body_fail'] += int(body_fail)
            per_radius[key]['occupied_hit'] += int(occ > 0)
            per_radius[key]['clearance_only'] += int(occ == 0)
            per_radius[key]['containment'] += int(unk + occ == 0)
            per_radius[key]['gap'] += int(unk > 0 and occ == 0)
            per_radius[key]['pred_only'] += int(stop_fail and not body_fail)
            if stop_fail and first[key] is None:
                first[key] = i
        times.append(time.perf_counter() - t0)

    times = np.asarray(times, float) * 1000.0
    out['geometry_ms'] = dict(median=round(float(np.median(times)), 4),
                              p95=round(float(np.percentile(times, 95)), 4),
                              p99=round(float(np.percentile(times, 99)), 4),
                              max=round(float(times.max()), 4))
    for key in RADII:
        per_radius[key]['first_stop_fail_frame'] = first[key]
        out[key] = per_radius[key]
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for rel in CASES:
        if not (ROOT / rel / 'evidence.jsonl').exists():
            continue
        rows.append(scan(rel))
    totals = dict(runs=len(rows),
                  frames_with_cert=sum(r['frames_with_cert'] for r in rows))
    for key in RADII:
        totals[key] = {field: sum(r[key][field] for r in rows)
                       for field in ('containment', 'clearance_only', 'occupied_hit',
                                     'gap', 'body_fail', 'pred_only')}
    (OUT / 'stop_volume.json').write_text(json.dumps(dict(
        schema='stop_volume_containment_v1', env=RENV, eps=EPS,
        radii=RADII, totals=totals, runs=rows), indent=1), encoding='utf-8')
    print(json.dumps(totals, indent=2))


if __name__ == '__main__':
    main()
