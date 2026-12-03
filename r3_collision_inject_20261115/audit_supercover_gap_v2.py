"""Offline audit, corrected: same as audit_supercover_gap.py but the traversal is not clipped.

The first version bounded lattice indices to a fixed window (x,y in -40..40/-80..20,
z in 0..16) and broke out of the loop at that bound, which silently replaced a
position at y = -62.9 m by the cell at y = -60 m. Those substituted cells were
unlabelled, so the first version reported flips that were an artefact of the clip.

This version traverses without a window and asserts the invariant a supercover must
satisfy: every cell the 0.2 m sampling visits is also visited by the traversal.
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
import audit_supercover_gap as A          # noqa: E402

CELL, RADIUS = A.CELL, A.RADIUS
OUT = ROOT / 'results/supercover_audit_20261120_v2'


def supercover(p0, p1):
    a = np.asarray(p0, float) / CELL
    b = np.asarray(p1, float) / CELL
    i = np.floor(a + .5).astype(int)
    d = b - a
    step = np.sign(d).astype(int)
    tmax = np.full(3, np.inf)
    tdelta = np.zeros(3)
    for k in range(3):
        if d[k] != 0:
            boundary = i[k] + .5 * step[k]
            tmax[k] = (boundary - a[k]) / d[k]
            tdelta[k] = 1. / abs(d[k])
    cells = {tuple(int(v) for v in i)}
    for _ in range(100000):
        k = int(np.argmin(tmax))
        if tmax[k] > 1. + 1e-12:
            break
        i[k] += step[k]
        tmax[k] += tdelta[k]
        cells.add(tuple(int(v) for v in i))
    return {A.key(np.asarray(c, float) * CELL) for c in cells}


def main():
    OUT.mkdir(exist_ok=True)
    report = []
    for rel in A.CASES:
        run = ROOT / rel
        checks, _, _, collisions = A.replay(run)
        seg_target = {r['segment']: r['target'] for r in A.ev_query_targets(run)}
        rows = []
        for r, occ, free in checks:
            pos = np.asarray(r['position'], float)
            tgt = np.asarray(r.get('target', seg_target[r['segment']]), float)
            horizon = r['horizon_m']
            delta = tgt - pos
            dist = float(np.linalg.norm(delta))
            end = pos + delta * (horizon / max(dist, 1e-9))
            centers = np.linspace(pos, end, max(2, int(horizon / .2) + 1))
            cor_s = {A.key(p) for p in centers}
            env_s = A.expand(cor_s)
            v_rec = ('blocked' if env_s & occ else 'undecidable' if cor_s - occ - free else 'clear')
            cor_c = supercover(pos, end)
            assert cor_s <= cor_c, f'supercover misses a sampled cell at seq {r["sequence"]}'
            env_c = A.expand(cor_c)
            v_sc = ('blocked' if env_c & occ else 'undecidable' if cor_c - occ - free else 'clear')
            fine = np.linspace(pos, end, max(2, int(horizon / .1) + 1))
            cor_f = {A.key(p) for p in fine}
            v_f = ('blocked' if A.expand(cor_f) & occ else 'undecidable' if cor_f - occ - free else 'clear')
            tub = A.tube(pos, end, A.BODY_R)
            rows.append(dict(seq=r['sequence'], kind=r['kind'], sample=r['sample'],
                             recorded=r['verdict'], replayed=v_rec, supercover=v_sc, fine=v_f,
                             cor_s=len(cor_s), cor_c=len(cor_c),
                             extra_cells=len(cor_c - cor_s),
                             extra_unknown=len((cor_c - cor_s) - occ - free),
                             extra_occupied=len((cor_c - cor_s) & occ),
                             fine_cells_missing=len(cor_c - cor_f),
                             tube_missing_sampled=len(tub - env_s),
                             tube_missing_supercover=len(tub - env_c),
                             tube_cells=len(tub)))
        out = OUT / (run.parent.name + '_' + run.name + '.json')
        out.write_text(json.dumps(rows, indent=1))
        flips = [r for r in rows if r['supercover'] != r['replayed']]
        counts = {k: sum(1 for r in rows if r['supercover'] == k) for k in ('clear', 'undecidable', 'blocked')}
        rec_counts = {k: sum(1 for r in rows if r['replayed'] == k) for k in ('clear', 'undecidable', 'blocked')}
        report.append(dict(run=rel, checks=len(rows),
                           replayed_matches_recorded=sum(1 for r in rows if r['recorded'] == r['replayed']),
                           flips=len(flips),
                           flip_kinds=sorted({f"{r['replayed']}->{r['supercover']}" for r in flips}),
                           verdict_counts_replayed=rec_counts, verdict_counts_supercover=counts,
                           queries_with_extra_cells=sum(1 for r in rows if r['extra_cells'] > 0),
                           extra_cells_total=sum(r['extra_cells'] for r in rows),
                           max_extra_cells=max((r['extra_cells'] for r in rows), default=0),
                           extra_unknown_total=sum(r['extra_unknown'] for r in rows),
                           extra_occupied_total=sum(r['extra_occupied'] for r in rows),
                           fine_flips=sum(1 for r in rows if r['fine'] != r['replayed']),
                           fine_cells_missing_total=sum(r['fine_cells_missing'] for r in rows),
                           tube_cells_total=sum(r['tube_cells'] for r in rows),
                           tube_missing_supercover_total=sum(r['tube_missing_supercover'] for r in rows)))
        print(rel, json.dumps(report[-1], indent=1))
    (OUT / 'report.json').write_text(json.dumps(report, indent=1))
    print('wrote', OUT / 'report.json')


if __name__ == '__main__':
    main()
