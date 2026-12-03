"""Exact capsule--AABB re-audit of the recorded gate queries.

r31 recomputed frame-level and one handover interval with exact voxel volume but
left the 1,049 CLEAR queries on the old centre-lattice cover test.  The 37
additional refusals therefore remain a centre-predicate number.  This script
replays the same queries with the exact cube predicate, so the query-level
refusal count has the same geometric semantics as the frame-level result.

Outputs results/continuous_volume_r32/contract_volume.json.
"""
from __future__ import annotations

import json, sys, math
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import CASES, replay                  # noqa: E402
from audit_contract_envelope import closure, horizon_of, EPS   # noqa: E402
from geometry_volume import segment_box_distance                    # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/continuous_volume_r32'
RENV, CELL = 0.4330, 0.75
HALF = CELL / 2.0


def candidate_cells(lo, hi, radius):
    lo = lo - radius - HALF
    hi = hi + radius + HALF
    k0 = np.ceil(lo / CELL - 1e-12).astype(int)
    k1 = np.floor(hi / CELL + 1e-12).astype(int)
    ii, jj, kk = np.meshgrid(np.arange(k0[0], k1[0] + 1),
                             np.arange(k0[1], k1[1] + 1),
                             np.arange(k0[2], k1[2] + 1), indexing='ij')
    return np.stack([ii.ravel(), jj.ravel(), kk.ravel()], axis=1) * CELL


def hits(p0, p1, free, occ, radius, cells=None):
    """Exact capsule vs non-free cubes: (unknown_count, occupied_count, occupied_cell)."""
    if cells is None:
        cells = candidate_cells(np.minimum(p0, p1), np.maximum(p0, p1), radius)
    unknown = occupied = 0
    first_occ = None
    for cell in cells:
        c = (float(cell[0]), float(cell[1]), float(cell[2]))
        if c in free:
            continue
        d = segment_box_distance(p0, p1, cell - HALF, cell + HALF)
        if d <= radius + 1e-9:
            if c in occ:
                occupied += 1
                if first_occ is None:
                    first_occ = c
            else:
                unknown += 1
    return unknown, occupied, first_occ


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _, _, _ = replay(run)
        name = Path(rel).name
        for q, occ, free in checks:
            if not occ:
                continue
            pos, end, speed, dhat = horizon_of(q)
            brake = closure(speed)
            r = dict(case=name, seq=q['sequence'], verdict=(q.get('verdict') or '').lower(),
                     speed=round(speed, 4), brake=round(brake, 4))
            for key, eps in EPS.items():
                rc = RENV + eps
                # one candidate superset for all three paths
                all_pts = np.stack([pos, end, end + dhat * brake])
                cells = candidate_cells(all_pts.min(axis=0), all_pts.max(axis=0), rc)
                unk, oc, first = hits(pos, end, free, occ, rc, cells)
                sunk, soc, _ = hits(pos, end + dhat * brake, free, occ, rc, cells)
                eunk, eoc, _ = hits(end, end + dhat * brake, free, occ, rc, cells)
                r[key] = dict(cover_missing=unk, cover_occ=oc, cover_first_occ=first,
                              sweep_missing=sunk, sweep_occ=soc,
                              end_sweep_occ=eoc)
            rows.append(r)

    summary = dict(schema='contract_volume_containment_v1', queries=len(rows),
                   env=RENV, eps=EPS, by_verdict={})
    for v in ('clear', 'blocked', 'undecidable'):
        sub = [r for r in rows if r['verdict'] == v]
        if not sub:
            continue
        summary['by_verdict'][v] = dict(
            queries=len(sub),
            cover_missing={k: sum(1 for r in sub if r[k]['cover_missing'] > 0) for k in EPS},
            cover_missing_cells={k: sum(r[k]['cover_missing'] for r in sub) for k in EPS},
            cover_occ={k: sum(1 for r in sub if r[k]['cover_occ'] > 0) for k in EPS},
            sweep_occ={k: sum(1 for r in sub if r[k]['sweep_occ'] > 0) for k in EPS},
            end_sweep_occ={k: sum(1 for r in sub if r[k]['end_sweep_occ'] > 0) for k in EPS},
            sweep_missing={k: sum(1 for r in sub if r[k]['sweep_missing'] > 0) for k in EPS})
    summary['worst_rows'] = [
        dict(case=r['case'], seq=r['seq'], verdict=r['verdict'],
             cover_missing=r['dynamic']['cover_missing'],
             sweep_occ=r['dynamic']['sweep_occ'])
        for r in sorted(rows, key=lambda x: -x['dynamic']['cover_missing'])[:10]]
    (OUT / 'contract_volume.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1),
                                              encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
