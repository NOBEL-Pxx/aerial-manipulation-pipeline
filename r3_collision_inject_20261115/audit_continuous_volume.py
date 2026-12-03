"""Exact capsule--AABB audit of every permitted frame interval.

The r31 audit volume-checked one highlighted handover and left 30,632 segments
on a centre-lattice predicate.  This script closes that gap: for every
consecutive frame pair whose start frame carries a permit, it tests the capsule
swept by the body ball against every non-free voxel cube in the certificate in
force at the start, using exact segment-to-AABB distance.

Outputs results/continuous_volume_r32/summary.json.
"""
from __future__ import annotations

import json, sys, time, math
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay                              # noqa: E402
from audit_exec_region import CASES, positions_of                    # noqa: E402
from audit_monitor_lead import frames_of                             # noqa: E402
from audit_handover import permit_index, RENV, EPS                  # noqa: E402
from audit_contract_envelope import closure                         # noqa: E402
from geometry_volume import segment_box_distance, point_box_distance  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/continuous_volume_r32'
CELL = 0.75
HALF = CELL / 2.0
RADII = {'eps0': RENV, 'eps015': RENV + 0.015,
         'eps208': RENV + EPS, 'eps400': RENV + 0.400,
         'eps1200': RENV + 1.200}


def candidate_cells(p0, p1, radius):
    """Cell centres whose cube can come within radius of the segment.

    The cube is half a cell wide, so a centre up to radius + h/2 away can still
    have a face inside the capsule; expanding by radius alone misses those.
    """
    lo = np.minimum(p0, p1) - radius - HALF
    hi = np.maximum(p0, p1) + radius + HALF
    k0 = np.ceil(lo / CELL - 1e-12).astype(int)
    k1 = np.floor(hi / CELL + 1e-12).astype(int)
    ii, jj, kk = np.meshgrid(np.arange(k0[0], k1[0] + 1),
                             np.arange(k0[1], k1[1] + 1),
                             np.arange(k0[2], k1[2] + 1), indexing='ij')
    return np.stack([ii.ravel(), jj.ravel(), kk.ravel()], axis=1) * CELL


def point_hits(p, free, occ, radius):
    """Exact point-ball containment; returns (unknown_hit, occupied_hit)."""
    lo = p - radius
    hi = p + radius
    k0 = np.ceil(lo / CELL - 1e-12).astype(int)
    k1 = np.floor(hi / CELL + 1e-12).astype(int)
    unknown = occupied = False
    for i in range(k0[0], k1[0] + 1):
        for j in range(k0[1], k1[1] + 1):
            for k in range(k0[2], k1[2] + 1):
                c = (float(i * CELL), float(j * CELL), float(k * CELL))
                if c in free:
                    continue
                box_lo = np.array(c) - HALF
                box_hi = np.array(c) + HALF
                if point_box_distance(p, box_lo, box_hi) <= radius + 1e-9:
                    if c in occ:
                        occupied = True
                    else:
                        unknown = True
    return unknown, occupied


def scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    n = len(positions_of(run))
    pos, sp, dh = frames_of(run, n)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = permit_index(tl, n)

    stats = {k: dict(fail=0, occ=0, unknown_cells=set(), occupied_cells=set(),
                     switch_fail=0, min_dist=math.inf, min_frame=None, min_cell=None)
             for k in RADII}
    endpoint_witness = []
    intervals = no_cert = switches = 0
    times = []
    first_fail = {k: None for k in RADII}

    for i in range(n - 1):
        j = fidx[i]
        intervals += 1
        if j < 0:
            no_cert += 1
            continue
        switching = fidx[i + 1] != j
        switches += int(switching)
        free_j, occ_j = tl[j][3], tl[j][2]
        p0, p1 = pos[i], pos[i + 1]

        t0 = time.perf_counter()
        cand = candidate_cells(p0, p1, max(RADII.values()))
        block_fail = {k: False for k in RADII}
        block_occ = {k: False for k in RADII}
        p0_fail = {k: False for k in RADII}
        p1_fail = {k: False for k in RADII}
        p0_occ = {k: False for k in RADII}
        p1_occ = {k: False for k in RADII}
        for cell in cand:
            c = (float(cell[0]), float(cell[1]), float(cell[2]))
            if c in free_j:
                continue
            box_lo = cell - HALF
            box_hi = cell + HALF
            d = segment_box_distance(p0, p1, box_lo, box_hi)
            is_occ = c in occ_j
            d0 = point_box_distance(p0, box_lo, box_hi)
            d1 = point_box_distance(p1, box_lo, box_hi)
            for key, radius in RADII.items():
                if d <= radius + 1e-9:
                    block_fail[key] = True
                    if is_occ:
                        block_occ[key] = True
                        stats[key]['occupied_cells'].add(c)
                    else:
                        stats[key]['unknown_cells'].add(c)
                    if d < stats[key]['min_dist']:
                        stats[key]['min_dist'] = d
                        stats[key]['min_frame'] = i
                        stats[key]['min_cell'] = c
                if d0 <= radius + 1e-9:
                    p0_fail[key] = True
                    p0_occ[key] = p0_occ[key] or is_occ
                if d1 <= radius + 1e-9:
                    p1_fail[key] = True
                    p1_occ[key] = p1_occ[key] or is_occ
        times.append(time.perf_counter() - t0)

        for key in RADII:
            if block_fail[key]:
                stats[key]['fail'] += 1
                stats[key]['occ'] += int(block_occ[key])
                stats[key]['switch_fail'] += int(switching)
                if first_fail[key] is None:
                    first_fail[key] = i
            if (not p0_fail[key]) and (not p1_fail[key]) and block_fail[key]:
                endpoint_witness.append(dict(key=key, frame=i, case=Path(rel).name,
                                             p0=[round(float(x), 6) for x in p0],
                                             p1=[round(float(x), 6) for x in p1]))
            if p0_fail[key] and not p1_fail[key]:
                pass

    times = np.asarray(times, float) * 1000.0
    row = dict(case=Path(rel).name, frames=n, intervals=intervals,
               no_cert_start=no_cert, switch=switches,
               tested=intervals - no_cert,
               median_ms=round(float(np.median(times)), 4),
               p95_ms=round(float(np.percentile(times, 95)), 4),
               p99_ms=round(float(np.percentile(times, 99)), 4),
               max_ms=round(float(times.max()), 4),
               endpoint_witness=len(endpoint_witness), first_fail=first_fail)
    for key in RADII:
        s = stats[key]
        row[key] = dict(fail=s['fail'], occupied_hit=s['occ'],
                        switch_fail=s['switch_fail'],
                        unknown_cells=len(s['unknown_cells']),
                        occupied_cells=len(s['occupied_cells']),
                        min_dist_m=None if math.isinf(s['min_dist']) else round(s['min_dist'], 6),
                        min_frame=s['min_frame'], min_cell=s['min_cell'])
    return row, endpoint_witness


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    witnesses = []
    for rel in CASES:
        if not (ROOT / rel / 'evidence.jsonl').exists():
            print('missing', rel)
            continue
        row, w = scan(rel)
        rows.append(row)
        witnesses.extend(w)
        print(Path(rel).name, json.dumps({k: row[k] for k in ('frames', 'intervals', 'tested', 'eps0', 'eps208')}, default=str))

    totals = dict(runs=len(rows),
                  frames=sum(r['frames'] for r in rows),
                  intervals=sum(r['intervals'] for r in rows),
                  no_cert_start=sum(r['no_cert_start'] for r in rows),
                  switch=sum(r['switch'] for r in rows),
                  tested=sum(r['tested'] for r in rows),
                  endpoint_witness=len(witnesses))
    for key in RADII:
        totals[key] = dict(
            fail=sum(r[key]['fail'] for r in rows),
            occupied_hit=sum(r[key]['occupied_hit'] for r in rows),
            switch_fail=sum(r[key]['switch_fail'] for r in rows),
            unknown_cells=len({(*r[key]['min_cell'],) for r in rows if r[key]['min_cell']}),
            min_dist_m=min((r[key]['min_dist_m'] for r in rows if r[key]['min_dist_m'] is not None), default=None))
    # global performance distribution across runs is not poolable from medians;
    # store per-run plus the maximum observed worst case.
    totals['max_ms'] = max(r['max_ms'] for r in rows)
    (OUT / 'summary.json').write_text(json.dumps(dict(
        schema='continuous_volume_containment_v1', env=RENV, eps=EPS,
        radii=RADII, totals=totals, runs=rows,
        endpoint_witness=witnesses[:20]), indent=1), encoding='utf-8')
    print(json.dumps(totals, indent=2))


if __name__ == '__main__':
    main()
