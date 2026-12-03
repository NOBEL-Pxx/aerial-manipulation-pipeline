"""Per-radius latency and counts for the compiled exact volume gate.

The r32 timing swept five radii at once and generated its candidate lattice at
the largest expansion (1.200 m, radius 1.633 m).  That is a sensitivity audit,
not the cost of the deployed predicate.  This script repeats the same exact
predicate at the two operating radii only, generating candidates at each radius,
so the reported milliseconds answer the question the controller actually asks.
"""
from __future__ import annotations

import json, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay                              # noqa: E402
from audit_exec_region import positions_of, CASES                # noqa: E402
from audit_monitor_lead import frames_of                            # noqa: E402
from audit_handover import permit_index, RENV, EPS                   # noqa: E402
from audit_contract_envelope import closure                          # noqa: E402
from exact_geometry import capsule_hits                              # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/exact_latency_r33'
RADII = {'r_env': RENV, 'r_env_eps': RENV + EPS}


def _warmup():
    capsule_hits(np.array([[0., 0., 0.], [0., .1, 0.]]), RENV, set(), set())


def interval_scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    n = len(positions_of(run))
    pos, sp, dh = frames_of(run, n)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = permit_index(tl, n)
    out = dict(case=Path(rel).name, intervals=0)
    times = {k: [] for k in RADII}
    counts = {k: dict(fail=0, unknown=0, occupied=0, cells=0) for k in RADII}
    for i in range(n - 1):
        j0, j1 = fidx[i], fidx[i + 1]
        if j0 < 0:
            continue
        free_j, occ_j = tl[j0][3], tl[j0][2]
        out['intervals'] += 1
        pts = np.vstack([pos[i], pos[i + 1]])
        for key, radius in RADII.items():
            t0 = time.perf_counter()
            r = capsule_hits(pts, radius, free_j, occ_j)
            times[key].append((time.perf_counter() - t0) * 1e3)
            counts[key]['cells'] += r['cells']
            counts[key]['unknown'] += int(r['unknown'] > 0)
            counts[key]['occupied'] += int(r['occupied'] > 0)
            counts[key]['fail'] += int(r['unknown'] + r['occupied'] > 0)
    for key in RADII:
        a = np.asarray(times[key], float)
        out[key] = dict(
            median=round(float(np.median(a)), 4),
            p95=round(float(np.percentile(a, 95)), 4),
            p99=round(float(np.percentile(a, 99)), 4),
            max=round(float(a.max()), 4),
            **counts[key])
    return out


def stop_scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    n = len(positions_of(run))
    pos, sp, dh = frames_of(run, n)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = permit_index(tl, n)
    out = dict(case=Path(rel).name, frames=0)
    times = {k: [] for k in RADII}
    counts = {k: dict(gap=0, occupied=0, cells=0) for k in RADII}
    for i in range(n):
        j = fidx[i]
        if j < 0:
            continue
        free_j, occ_j = tl[j][3], tl[j][2]
        stop_end = pos[i] + dh[i] * closure(max(float(sp[i]), 0.0))
        pts = np.vstack([pos[i], stop_end])
        out['frames'] += 1
        for key, radius in RADII.items():
            t0 = time.perf_counter()
            r = capsule_hits(pts, radius, free_j, occ_j)
            times[key].append((time.perf_counter() - t0) * 1e3)
            counts[key]['cells'] += r['cells']
            counts[key]['gap'] += int(r['unknown'] > 0)
            counts[key]['occupied'] += int(r['occupied'] > 0)
    for key in RADII:
        a = np.asarray(times[key], float)
        out[key] = dict(
            median=round(float(np.median(a)), 4),
            p95=round(float(np.percentile(a, 95)), 4),
            p99=round(float(np.percentile(a, 99)), 4),
            max=round(float(a.max()), 4),
            **counts[key])
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    _warmup()
    rows = []
    for rel in CASES:
        if not (ROOT / rel / 'evidence.jsonl').exists():
            continue
        row = interval_scan(rel)
        row.update({f'stop_{k}': v for k, v in stop_scan(rel).items()
                    if k not in ('case',)})
        rows.append(row)
        print(row['case'], row['intervals'], flush=True)
    totals = dict(runs=len(rows), intervals=sum(r['intervals'] for r in rows),
                  frames=sum(r['stop_frames'] for r in rows))
    for key in RADII:
        for prefix in ('', 'stop_'):
            totals[prefix + key] = {
                f: sum(r[prefix + key][f] for r in rows)
                for f in ('fail' if prefix == '' else 'gap', 'unknown' if prefix == '' else 'occupied', 'cells')}
            totals[prefix + key]['max'] = max(r[prefix + key]['max'] for r in rows)
    (OUT / 'summary.json').write_text(json.dumps(dict(
        schema='exact_latency_operating_radii_v1', radii=RADII, totals=totals,
        runs=rows), indent=1), encoding='utf-8')
    print(json.dumps(totals, indent=2))


if __name__ == '__main__':
    main()
