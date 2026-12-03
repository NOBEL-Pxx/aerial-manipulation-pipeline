"""Offline audit: replace the sampled centre-line by a full voxel supercover.

Read-only on recorded runs. Rebuilds the map state at every guarded query by
replaying map_delta events, reproduces the recorded two-tier verdict first, then
recomputes it with (a) a supercover corridor instead of 0.2 m sampling and
(b) an envelope grown from that corridor. Reports extra cells and verdict flips.

No GPU, no Isaac Sim, no import of the live controller modules.
"""
import json, math, sys
from pathlib import Path
import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
CELL = .75
RADIUS = .55
BODY_R = .433

OUT = ROOT / 'results/supercover_audit_20261120'
CASES = [
    'results/guarded_fallback_gui_v2_20261119/unseen_guarded',
    'results/guarded_fallback_gui_v2_20261119/visible_guarded',
    'results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate',
    'results/braking_boundary_20261120/v0.35_d1.00',
    'results/braking_boundary_20261120/v0.35_d0.70',
]


def key(p):
    return tuple(np.round(np.asarray(p, float) / CELL) * CELL)


def supercover(p0, p1):
    """Amanatides-Woo traversal in the gate's own rounded-cell lattice.

    The gate labels a cell by key(round(p / CELL) * CELL), i.e. cell k spans
    [(k - .5) * CELL, (k + .5) * CELL).  Sampling rounds the point, so a fast
    segment can jump over cells entirely; this returns every cell the segment
    touches under the same lattice convention.
    """
    a = np.asarray(p0, float) / CELL
    b = np.asarray(p1, float) / CELL
    i = np.floor(a + .5).astype(int)
    d = b - a
    step = np.sign(d).astype(int)
    tmax = np.full(3, np.inf); tdelta = np.zeros(3)
    for k in range(3):
        if d[k] != 0:
            boundary = i[k] + .5 * step[k]
            tmax[k] = (boundary - a[k]) / d[k]
            tdelta[k] = 1. / abs(d[k])
    cells = {tuple(np.clip(i, LOWI, HIGHI))}
    while True:
        k = int(np.argmin(tmax))
        if tmax[k] > 1. + 1e-12:
            break
        i[k] += step[k]
        if i[k] < LOWI[k] or i[k] > HIGHI[k]:
            break
        tmax[k] += tdelta[k]
        cells.add(tuple(i))
    return {(float(ci) * CELL, float(cj) * CELL, float(ck) * CELL) for ci, cj, ck in cells}


LOWI = np.asarray([-40, -80, 0], dtype=int)   # indices, not metres
HIGHI = np.asarray([40, 20, 16], dtype=int)

OFF = np.array([(x, y, z) for x in (-RADIUS, 0., RADIUS)
                for y in (-RADIUS, 0., RADIUS)
                for z in (-RADIUS, 0., RADIUS)])


def expand(cells):
    return {key(np.asarray(c, float) + o) for c in cells for o in OFF}


def ev_query_targets(run):
    ev = [json.loads(x) for x in (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
    return [r for r in ev if r['kind'] == 'guarded_query' and 'target' in r]


BARRIER = np.asarray([7.529372469169174, -26.968663964602037, 8.0])
BARRIER_SCALE = np.asarray([5., 5., 8.])


def box_withdraw(free, box):
    """Reproduce WM_ABLATE_BOX: free labels whose cell centre is inside the barrier
    volume are withdrawn to unknown for the gate only."""
    if box is None:
        return free
    c, scale = box
    half = np.asarray(scale, float) / 2.
    kept = {k for k in free
            if not np.all(np.abs(np.asarray(k, float) - c) <= half + 1e-9)}
    return kept


def run_env(run):
    cfg = run / 'config.json'
    if not cfg.exists():
        return {}
    return json.loads(cfg.read_text(encoding='utf-8')).get('environment', {})


def replay(run):
    """Rebuild the map the gate could see, using only deltas strictly before each query.

    Deltas recorded at the same sample as a query arrive after that query in
    execution order (the label is committed once the voxel is observed), so a
    same-sequence delta must not be visible to the query at that sample.
    """
    ev = [json.loads(x) for x in (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines()]
    box = None
    for r in ev:
        if r['kind'] == 'ablate_box':
            box = (np.asarray(r['barrier'], float), np.asarray(r['scale'], float))
            print('  ablate box withdraw active (logged), centre', r['barrier'])
            break
    if box is None and str(run_env(run).get('WM_ABLATE_BOX', '0')) == '1':
        box = (BARRIER, BARRIER_SCALE)
        print('  ablate box withdraw active (WM_ABLATE_BOX=1, unseen barrier pose)')
    deltas = [r for r in ev if r['kind'] == 'map_delta']
    queries = [r for r in ev if r['kind'] == 'guarded_query']
    collisions = sum(1 for q in queries
                     if any(d['sequence'] == q['sequence'] for d in deltas))
    occ, free = set(), set()
    checks, p = [], 0
    for q in queries:
        while p < len(deltas) and deltas[p]['sequence'] < q['sequence']:
            r = deltas[p]
            for c in r['added_free']: free.add(tuple(c))
            for c in r['removed_free']: free.discard(tuple(c))
            for c in r['added_occupied']: occ.add(tuple(c))
            for c in r['removed_occupied']: occ.discard(tuple(c))
            p += 1
        checks.append((q, set(occ), box_withdraw(set(free), box)))
    while p < len(deltas):
        r = deltas[p]
        for c in r['added_free']: free.add(tuple(c))
        for c in r['removed_free']: free.discard(tuple(c))
        for c in r['added_occupied']: occ.add(tuple(c))
        for c in r['removed_occupied']: occ.discard(tuple(c))
        p += 1
    return checks, occ, free, collisions


def tube(p0, p1, r):
    """Cells whose centre lies within r of the segment: the body's swept volume at
    cell resolution, assuming a ball of radius r carried along the segment."""
    lo = np.floor((np.minimum(p0, p1) - r) / CELL - .5).astype(int)
    hi = np.ceil((np.maximum(p0, p1) + r) / CELL + .5).astype(int)
    lo = np.maximum(lo, LOWI); hi = np.minimum(hi, HIGHI)
    g = np.stack(np.meshgrid(np.arange(lo[0], hi[0] + 1),
                             np.arange(lo[1], hi[1] + 1),
                             np.arange(lo[2], hi[2] + 1), indexing='ij'), -1).reshape(-1, 3)
    pts = g.astype(float) * CELL
    d = p1 - p0
    L2 = float(d @ d)
    t = np.clip(((pts - p0) @ d) / max(L2, 1e-12), 0., 1.)
    closest = p0 + t[:, None] * d
    dist = np.linalg.norm(pts - closest, axis=1)
    return {key(pts[i]) for i in np.flatnonzero(dist <= r)}



def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            print('SKIP missing', rel); continue
        checks, occ_final, free_final, collisions = replay(run)
        summ = json.loads((run / 'summary.json').read_text())
        print(rel, 'checks', len(checks), 'final free/occ', len(free_final), len(occ_final),
              'summary known_free', summ.get('known_free_voxels'), 'occ', summ.get('occupied_voxels'),
              'same-sequence collisions', collisions)
        rows = []
        seg_target = {}
        for r in ev_query_targets(run):
            seg_target[r['segment']] = r['target']
        for r, occ, free in checks:
            pos = np.asarray(r['position'], float)
            tgt = np.asarray(r.get('target', seg_target[r['segment']]), float)
            horizon = r['horizon_m']
            delta = tgt - pos
            dist = float(np.linalg.norm(delta))
            end = pos + delta * (horizon / max(dist, 1e-9))
            # recorded rule, recomputed from scratch with the sample grid
            step = max(2, int(horizon / .2) + 1)
            centers = np.linspace(pos, end, step)
            cor_s = {key(p) for p in centers}
            env_s = expand(cor_s)
            v_rec = ('blocked' if env_s & occ else 'undecidable' if cor_s - occ - free else 'clear')
            # supercover variant
            cor_c = supercover(pos, end)
            env_c = expand(cor_c)
            v_sc = ('blocked' if env_c & occ else 'undecidable' if cor_c - occ - free else 'clear')
            # finer sampling variant: is the gap only a resolution choice?
            fine = np.linspace(pos, end, max(2, int(horizon / .1) + 1))
            cor_f = {key(p) for p in fine}
            v_f = ('blocked' if expand(cor_f) & occ else 'undecidable' if cor_f - occ - free else 'clear')
            tub = tube(pos, end, BODY_R)
            miss_s = tub - env_s
            miss_c = tub - env_c
            rows.append(dict(seq=r['sequence'], kind=r['kind'], sample=r['sample'],
                             recorded=r['verdict'], replayed=v_rec, supercover=v_sc, fine=v_f,
                             cor_s=len(cor_s), cor_c=len(cor_c), cor_f=len(cor_f),
                             fine_cells_missing=len(cor_c - cor_f),
                             extra_cells=len(cor_c - cor_s),
                             extra_unknown=len((cor_c - cor_s) - occ - free),
                             extra_occupied=len((cor_c - cor_s) & occ),
                             tube_cells=len(tub),
                             tube_missing_sampled=len(miss_s),
                             tube_missing_supercover=len(miss_c),
                             tube_missing_unknown=len(miss_s - occ - free),
                             tube_missing_occupied=len(miss_s & occ),
                             horizon=horizon))
        out = OUT / (run.parent.name + '_' + run.name + '.json')
        out.write_text(json.dumps(rows, indent=1))
        rec_match = sum(r['recorded'] == r['replayed'] for r in rows)
        flips = [r for r in rows if r['supercover'] != r['replayed']]
        report.append(dict(run=rel, checks=len(rows), replayed_matches_recorded=rec_match,
                           flips=len(flips),
                           fine_flips=sum(1 for r in rows if r['fine'] != r['replayed']),
                           fine_cells_missing_total=sum(r['fine_cells_missing'] for r in rows),
                           queries_with_extra_cells=sum(1 for r in rows if r['extra_cells'] > 0),
                           max_extra_cells=max((r['extra_cells'] for r in rows), default=0),
                           extra_unknown_total=sum(r['extra_unknown'] for r in rows),
                           tube_cells_total=sum(r['tube_cells'] for r in rows),
                           tube_missing_sampled_total=sum(r['tube_missing_sampled'] for r in rows),
                           tube_missing_supercover_total=sum(r['tube_missing_supercover'] for r in rows),
                           tube_missing_unknown_total=sum(r['tube_missing_unknown'] for r in rows),
                           tube_missing_occupied_total=sum(r['tube_missing_occupied'] for r in rows),
                           verdict_counts_replayed={k: sum(1 for r in rows if r['replayed'] == k)
                                                     for k in ('clear', 'undecidable', 'blocked')},
                           verdict_counts_supercover={k: sum(1 for r in rows if r['supercover'] == k)
                                                      for k in ('clear', 'undecidable', 'blocked')},
                           flip_examples=flips[:5]))
        print('  replay matches recorded:', rec_match, '/', len(rows), '| flips:', len(flips),
              '| max extra cells:', max((r['extra_cells'] for r in rows), default=0))
    (OUT / 'report.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2)[:4000])


if __name__ == '__main__':
    main()
