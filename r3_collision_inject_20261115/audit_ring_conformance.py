"""Is the exclusion ring a conservative realisation of the documented 0.55 m geometry?

The documented rule excludes every lattice cell that the segment thickened by 0.55 m
touches. The implemented rule excludes the segment's cells dilated by one cell on each
axis. Those are not the same set: this sweep asks, query by query, whether the
specification set is contained in the implemented set, i.e. whether a cell the
specification requires can be missing from what the gate checks. A missing *occupied*
cell is a false clear, which is the failure mode the ring exists to prevent; a missing
*free* cell is a silent widening of the promise.

Two implementations are swept: v3 (supercover corridor + one-cell dilation) and v2
(0.2 m samples + 0.55 m offsets, rounded to the nearest cell). Cells are the gate's
lattice, cell k spanning [(k-.5)c, (k+.5)c]. Segment-to-cell distance is computed by a
dense grid in t and refined by ternary search where the coarse value is near the radius,
which is where a decision can turn.
"""
import json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
import guarded_inspection_v2 as g2
import guarded_inspection_v3 as g3
from audit_supercover_gap import CASES, replay

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/ring_conformance_20261120'
CELL = 0.75
RADIUS = 0.55
HALF = CELL / 2.
NT = 65


def seg_cell_dist(p0, p1, centers):
    """Distance from the segment p0->p1 to each cell box (centres given)."""
    t = np.linspace(0., 1., NT)[None, :, None]
    pts = p0[None, None, :] + t * (p1 - p0)[None, None, :]
    lo = centers[:, None, :] - HALF
    hi = centers[:, None, :] + HALF
    q = np.clip(pts, lo, hi)
    d = np.linalg.norm(pts - q, axis=2).min(axis=1)

    refine = np.flatnonzero(np.abs(d - RADIUS) < 0.02)
    for j in refine:
        c, l, h = centers[j], lo[j, 0], hi[j, 0]
        a, b = 0., 1.
        for _ in range(60):
            m1 = a + (b - a) / 3.
            m2 = b - (b - a) / 3.
            f1 = np.linalg.norm(np.clip(p0 + m1 * (p1 - p0), l, h)
                                - (p0 + m1 * (p1 - p0)))
            f2 = np.linalg.norm(np.clip(p0 + m2 * (p1 - p0), l, h)
                                - (p0 + m2 * (p1 - p0)))
            if f1 <= f2:
                b = m2
            else:
                a = m1
        tt = 0.5 * (a + b)
        pts_t = np.clip(p0 + tt * (p1 - p0), l, h)
        d[j] = np.linalg.norm(pts_t - (p0 + tt * (p1 - p0)))
    return d


def spec_cells(p0, p1):
    lo = np.minimum(p0, p1) - RADIUS - CELL
    hi = np.maximum(p0, p1) + RADIUS + CELL
    i0 = np.floor(lo / CELL).astype(int); i1 = np.ceil(hi / CELL).astype(int)
    g = np.stack(np.meshgrid(np.arange(i0[0], i1[0] + 1), np.arange(i0[1], i1[1] + 1),
                             np.arange(i0[2], i1[2] + 1), indexing='ij'), -1).reshape(-1, 3)
    centers = g.astype(float) * CELL
    d = seg_cell_dist(p0, p1, centers)
    keep = g[d <= RADIUS - 1e-9]
    return {tuple(float(x) * CELL for x in c) for c in keep}


def endpoint_of(p0, target, velocity):
    delta = target - p0
    distance = float(np.linalg.norm(delta))
    speed = max(float(np.linalg.norm(velocity)), .5)
    horizon = min(distance, .6 + speed * .4 + speed * speed / 3.)
    return p0 + delta * (horizon / max(distance, 1e-9))


def compare(p0, p1, velocity):
    spec = spec_cells(p0, p1)
    v3 = {tuple(c) for c in g3.guarded_motion_evidence(p0, p1, velocity, set(), set())['sample_cells']}
    v2 = {tuple(c) for c in g2.guarded_motion_evidence(p0, p1, velocity, set(), set())['sample_cells']}
    return dict(spec=len(spec), v3=len(v3), v2=len(v2),
                miss3=sorted(spec - v3), miss2=sorted(spec - v2),
                over3=len(v3 - spec), over2=len(v2 - spec))


def synthetic(n_dirs=64, phases=8, lengths=(0.60, 0.75, 0.88), seed=7):
    rng = np.random.default_rng(seed)
    dirs = []
    for _ in range(n_dirs):
        v = rng.normal(size=3)
        dirs.append(v / np.linalg.norm(v))
    out = []
    for u in dirs:
        for ph in range(phases):
            base = rng.uniform(-CELL / 2, CELL / 2, size=3)   # lattice phase
            for L in lengths:
                p0 = base
                p1 = base + np.asarray(u) * L
                out.append((p0, p1, np.asarray(u) * .5))
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for p0, p1, vel in synthetic():
        r = compare(np.asarray(p0, float), np.asarray(p1, float), vel)
        r['src'] = 'synthetic'
        r['miss3_n'] = len(r['miss3']); r['miss2_n'] = len(r['miss2'])
        rows.append(r)

    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _, _, _ = replay(run)
        for q, occ, _f in checks:
            p0 = np.asarray(q['position'], float)
            p1 = endpoint_of(p0, np.asarray(q['target'], float),
                             np.asarray(q.get('velocity', [0., 0., 0.]), float))
            r = compare(p0, p1, np.asarray(q.get('velocity', [0., 0., 0.]), float))
            r.update(src='real', case=Path(rel).name, seq=q['sequence'],
                     verdict=q.get('verdict'))
            r['miss3_n'] = len(r['miss3']); r['miss2_n'] = len(r['miss2'])
            r['miss3_occupied'] = sum(1 for c in r['miss3'] if tuple(c) in occ)
            r['miss2_occupied'] = sum(1 for c in r['miss2'] if tuple(c) in occ)
            rows.append(r)

    syn = [r for r in rows if r['src'] == 'synthetic']
    real = [r for r in rows if r['src'] == 'real']
    summary = dict(
        synthetic_queries=len(syn),
        real_queries=len(real),
        synthetic_miss3=sum(r['miss3_n'] for r in syn),
        synthetic_miss3_queries=sum(1 for r in syn if r['miss3_n']),
        synthetic_miss2=sum(r['miss2_n'] for r in syn),
        synthetic_miss2_queries=sum(1 for r in syn if r['miss2_n']),
        real_miss3=sum(r['miss3_n'] for r in real),
        real_miss3_queries=sum(1 for r in real if r['miss3_n']),
        real_miss3_occupied=sum(r.get('miss3_occupied', 0) for r in real),
        real_miss2=sum(r['miss2_n'] for r in real),
        real_miss2_queries=sum(1 for r in real if r['miss2_n']),
        real_miss2_occupied=sum(r.get('miss2_occupied', 0) for r in real),
        real_spec_cells_mean=round(float(np.mean([r['spec'] for r in real])), 2),
        real_v3_cells_mean=round(float(np.mean([r['v3'] for r in real])), 2),
        real_v2_cells_mean=round(float(np.mean([r['v2'] for r in real])), 2),
        real_v3_over_spec_mean=round(float(np.mean([r['over3'] for r in real])), 2),
    )
    (OUT / 'summary.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1),
                                      encoding='utf-8')
    print(json.dumps(summary, indent=2))
    bad = [r for r in rows if r['miss3_n'] or r['miss2_n']]
    for r in bad[:6]:
        print('miss', {k: r[k] for k in r if k in ('src', 'case', 'seq', 'spec', 'v3', 'v2',
                                                   'miss3_n', 'miss2_n', 'over3')})
        print('   miss3', r['miss3'][:4], ' miss2', r['miss2'][:4])


if __name__ == '__main__':
    main()
