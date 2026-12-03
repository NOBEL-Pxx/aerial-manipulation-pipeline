"""Resolution and boundary sensitivity of the 954 exact refusals (r35).

The r32 audit charged every CLEAR query with the exact capsule at the 0.75 m
lattice and found 954 failures at epsilon = 0.208 m.  This script asks whether
that count is an artifact of the lattice by changing the lattice, not by
changing the predicate: a coarser 1.5 m map merges eight cells (any occupied ->
occupied, all free -> free, else unknown), a finer 0.375 m map leaves the
labelled union unchanged, and a boundary erosion d removes the outer shell of
each unknown cube, which is the optimistic limit of a finer sensor resolving
that shell as free.  A min-penetration distribution separates a thin frontier
from a gap that reaches deep into unlabelled space.

The 0.375 m case is analytic: subdividing a free cube leaves eight free cubes,
subdividing an unknown cube leaves eight unknown cubes, so the union, and with
it every distance, is unchanged.  It is recorded as identity rather than
recomputed.

Outputs results/continuous_volume_r35/resolution.json.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import CASES, replay                  # noqa: E402
from audit_contract_envelope import closure, horizon_of, EPS   # noqa: E402
from geometry_volume import segment_box_distance                    # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/continuous_volume_r35'
RENV, CELL = 0.4330, 0.75
EPS_DYNAMIC = 0.208


def candidate_cells(lo, hi, radius, cell):
    half = cell / 2.0
    lo = lo - radius - half
    hi = hi + radius + half
    k0 = np.ceil(lo / cell - 1e-12).astype(int)
    k1 = np.floor(hi / cell + 1e-12).astype(int)
    ii, jj, kk = np.meshgrid(np.arange(k0[0], k1[0] + 1),
                             np.arange(k0[1], k1[1] + 1),
                             np.arange(k0[2], k1[2] + 1), indexing='ij')
    return np.stack([ii.ravel(), jj.ravel(), kk.ravel()], axis=1) * cell


def hits(p0, p1, free, occ, radius, cell, cellshrink=0.0):
    cells = candidate_cells(np.minimum(p0, p1), np.maximum(p0, p1), radius, cell)
    half = cell / 2.0
    unknown = occupied = 0
    best = 1e300
    for c in cells:
        key = (float(c[0]), float(c[1]), float(c[2]))
        if key in free and key not in occ:
            continue
        lo = c - half
        hi = c + half
        if cellshrink > 0.0 and key not in occ:
            lo = lo + cellshrink
            hi = hi - cellshrink
            if np.any(hi <= lo):
                continue
        d = segment_box_distance(p0, p1, lo, hi)
        if d <= radius + 1e-9:
            if key in occ:
                occupied += 1
            else:
                unknown += 1
            best = min(best, float(d))
    return unknown, occupied, (None if best >= 1e299 else best)


def coarsen(free, occ):
    """Merge 2x2x2 blocks of the 0.75 m map into 1.5 m cells."""
    free15, occ15 = set(), set()
    keys = free | occ
    for x, y, z in keys:
        block = (int(np.floor(x / 1.5) * 1.5), int(np.floor(y / 1.5) * 1.5),
                 int(np.floor(z / 1.5) * 1.5))
        if block in occ15:
            continue
        children = [(block[0] + dx, block[1] + dy, block[2] + dz)
                    for dx in (0.0, 0.75) for dy in (0.0, 0.75) for dz in (0.0, 0.75)]
        if any(ch in occ for ch in children):
            occ15.add(block)
            free15.discard(block)
        elif all(ch in free for ch in children):
            free15.add(block)
    return free15, occ15


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    coarse_total = 0
    clear_total = 0
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _, _, _ = replay(run)
        for q, occ, free in checks:
            if (q.get('verdict') or '').lower() != 'clear':
                continue
            clear_total += 1
            pos, end, speed, dhat = horizon_of(q)
            brake = closure(speed)
            radius = RENV + EPS_DYNAMIC
            p1 = end + dhat * brake
            base_unknown, base_occ, base_best = hits(pos, p1, free, occ, radius, CELL)
            free15, occ15 = coarsen(free, occ)
            coarse_unknown, coarse_occ, _ = hits(pos, p1, free15, occ15, radius, 1.5)
            if coarse_unknown > 0:
                coarse_total += 1
            if base_unknown == 0:
                continue
            row = dict(case=Path(rel).name, seq=q['sequence'], speed=round(speed, 4),
                       radius=radius,
                       base_unknown=base_unknown, base_occ=base_occ,
                       coarse_unknown=coarse_unknown, coarse_occ=coarse_occ,
                       min_distance_m=base_best,
                       penetration_m=None if base_best is None else round(radius - base_best, 6),
                       erosion={})
            for shrink in (0.125, 0.25, 0.35):
                u, o, _ = hits(pos, p1, free, occ, radius, CELL, cellshrink=shrink)
                row['erosion'][str(shrink)] = dict(unknown=u, occupied=o)
            rows.append(row)
    base = len(rows)
    coarse = coarse_total
    coarse_baseline = sum(1 for r in rows if r['coarse_unknown'] > 0)
    pens = [r['penetration_m'] for r in rows if r['penetration_m'] is not None]
    quant = {}
    if pens:
        for q in (0.1, 0.25, 0.5, 0.75, 0.9, 0.99):
            quant[str(q)] = float(np.quantile(pens, q))
    erosion = {}
    for key in ('0.125', '0.25', '0.35'):
        erosion[key] = sum(1 for r in rows if r['erosion'][key]['unknown'] > 0)
    summary = dict(
        schema='exact_resolution_sensitivity_v1',
        epsilon_m=EPS_DYNAMIC, radius_m=RENV + EPS_DYNAMIC,
        clear_queries=clear_total,
        base_refusals=base,
        coarse_1p5_refusals=coarse,
        coarse_refusals_among_baseline=coarse_baseline,
        fine_0p375_refusals=base,
        fine_note='subdividing the labelled union is exactly identity; no new '
                  'labels are created, so the count cannot change without new sensing',
        erosion_refusals=erosion,
        erosion_note='outer shell of each unknown cube removed; optimistic limit of '
                     'a finer sensor resolving that shell as free',
        penetration_m=dict(min=min(pens) if pens else None,
                           max=max(pens) if pens else None, quantiles=quant),
        rows=rows)
    (OUT / 'resolution.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    print(json.dumps({k: v for k, v in summary.items() if k != 'rows'}, indent=2))


if __name__ == '__main__':
    main()
