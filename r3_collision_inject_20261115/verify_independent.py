"""Second, independent implementation of the coverage verdict.

Why this exists: the gate (guarded_inspection_v3), the offline audit
(audit_supercover_gap_v2) and the equivalence check (check_v3_equivalence) all
descend from one traversal written once. An audit that shares code with the thing
it audits cannot catch a shared bug. This file therefore re-derives the verdict
without importing any of them, and with a deliberately different method:

  * traversal: exact rational slab clipping (fractions.Fraction) over a bounded
    candidate box -- every candidate cell is tested for intersection with the
    closed segment, instead of marching cell by cell (Amanatides-Woo).
  * expansion: the +-radius envelope is computed as an integer lattice dilation
    and then re-proved by rational rounding, instead of rounding float offsets.
  * map state: rebuilt from the recorded map_delta log with its own merge order.
  * no numpy anywhere.

Agreement is reported per query against the recorded v3 verdict and the recorded
corridor size. Disagreements are listed individually, not summarised away.
"""
import json
from fractions import Fraction
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/independent_check_20261120'
CELL = Fraction(3, 4)                     # 0.75 m, exact
RADIUS_M = Fraction(55, 100)              # 0.55 m envelope, exact
CASES = [
    ('results/guarded_fallback_gui_v2_20261119/unseen_guarded', 'guarded_fallback_gui_v2_20261119_unseen_guarded.json'),
    ('results/guarded_fallback_gui_v2_20261119/visible_guarded', 'guarded_fallback_gui_v2_20261119_visible_guarded.json'),
    ('results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate',
     'guarded_fallback_gui_v2_ablate_20261119_unseen_guarded_ablate.json'),
    ('results/braking_boundary_20261120/v0.35_d1.00', 'braking_boundary_20261120_v0.35_d1.00.json'),
    ('results/braking_boundary_20261120/v0.35_d0.70', 'braking_boundary_20261120_v0.35_d0.70.json'),
]
AUDIT = ROOT / 'results/supercover_audit_20261120_v2'
BARRIER = (Fraction(7529372469, 1000000000), Fraction(-26968663965, 1000000000), Fraction(8))
BARRIER_SCALE = (Fraction(5), Fraction(5), Fraction(8))


# ---------------------------------------------------------------- exact helpers
def rat(x):
    """Exact rational image of a float, no rounding applied."""
    return Fraction(float(x))


def round_half_even(fr):
    """numpy's np.round on a Fraction: nearest integer, ties to even."""
    floor = fr.numerator // fr.denominator
    rem = fr - floor
    if rem > Fraction(1, 2):
        return floor + 1
    if rem < Fraction(1, 2):
        return floor
    return floor if floor % 2 == 0 else floor + 1


def cell_key_from_index(i, j, k):
    """The gate's lattice key: a cell index maps to a point on the CELL grid."""
    return (float(i * CELL), float(j * CELL), float(k * CELL))


def index_of(point):
    """Which lattice cell contains a world point, under the gate's rounding convention."""
    return tuple(round_half_even(rat(p) / CELL) for p in point)


def segment_cells(p0, p1):
    """Every closed cell the segment touches, by exact slab clipping.

    A cell with index i covers [(i - 1/2)CELL, (i + 1/2)CELL] on each axis (the gate
    labels cells by their centre, so this is the same partition it uses). For each
    candidate cell in the bounding box, the parameter interval where the segment
    lies inside the box on all three axes is intersected; a non-empty result means
    the segment enters that cell.
    """
    a = [rat(p) for p in p0]
    b = [rat(p) for p in p1]
    d = [b[i] - a[i] for i in range(3)]
    box_lo, box_hi = [], []
    for i in range(3):
        lo_w = min(a[i], b[i])
        hi_w = max(a[i], b[i])
        box_lo.append(round_half_even(lo_w / CELL) - 1)
        box_hi.append(round_half_even(hi_w / CELL) + 1)
    cells = set()
    for i in range(box_lo[0], box_hi[0] + 1):
        for j in range(box_lo[1], box_hi[1] + 1):
            for k in range(box_lo[2], box_hi[2] + 1):
                lo = [Fraction(2 * ii - 1, 2) * CELL for ii in (i, j, k)]
                hi = [Fraction(2 * ii + 1, 2) * CELL for ii in (i, j, k)]
                t_lo, t_hi = Fraction(0), Fraction(1)
                missed = False
                for axis in range(3):
                    if d[axis] == 0:
                        if not (lo[axis] <= a[axis] <= hi[axis]):
                            missed = True
                            break
                        continue
                    t1 = (lo[axis] - a[axis]) / d[axis]
                    t2 = (hi[axis] - a[axis]) / d[axis]
                    if t1 > t2:
                        t1, t2 = t2, t1
                    t_lo = max(t_lo, t1)
                    t_hi = min(t_hi, t2)
                    if t_lo > t_hi:
                        missed = True
                        break
                if not missed:
                    cells.add((i, j, k))
    return cells


def envelope(corridor):
    """Lattice dilation by the envelope radius: index offsets {-1,0,1} on each axis.

    Proved rather than assumed: RADIUS/CELL = 0.7333..., which rounds to one cell on
    every axis and never to zero or two, so the dilation is exactly the 27-neighbourhood.
    """
    reach = round_half_even(RADIUS_M / CELL)
    assert reach == 1, reach
    out = set()
    for (i, j, k) in corridor:
        for di in (-reach, 0, reach):
            for dj in (-reach, 0, reach):
                for dk in (-reach, 0, reach):
                    out.add((i + di, j + dj, k + dk))
    return out


def as_keys(indices):
    return {cell_key_from_index(*c) for c in indices}


# ------------------------------------------------------------------- map replay
def reconstruct(run):
    """Map state strictly before each query, from the recorded delta stream."""
    events = [json.loads(line) for line in
              (run / 'evidence.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    box = None
    for r in events:
        if r['kind'] == 'ablate_box':
            box = (tuple(rat(x) for x in r['barrier']), tuple(rat(x) for x in r['scale']))
            break
    if box is None:
        env = json.loads((run / 'config.json').read_text(encoding='utf-8')).get('environment', {})
        if str(env.get('WM_ABLATE_BOX', '0')) == '1':
            box = (BARRIER, BARRIER_SCALE)
    deltas = [r for r in events if r['kind'] == 'map_delta']
    queries = [r for r in events if r['kind'] == 'guarded_query']
    occupied, free = set(), set()
    states, p = [], 0
    for q in queries:
        while p < len(deltas) and deltas[p]['sequence'] < q['sequence']:
            apply_delta(deltas[p], occupied, free)
            p += 1
        states.append((q, set(occupied), withdraw(set(free), box)))
    return states


def apply_delta(r, occupied, free):
    for c in r['added_free']:
        free.add(tuple(float(x) for x in c))
    for c in r['removed_free']:
        free.discard(tuple(float(x) for x in c))
    for c in r['added_occupied']:
        occupied.add(tuple(float(x) for x in c))
    for c in r['removed_occupied']:
        occupied.discard(tuple(float(x) for x in c))


def withdraw(free, box):
    """WM_ABLATE_BOX: free cells whose centre sits inside the barrier read as unknown."""
    if box is None:
        return free
    centre, scale = box
    half = [s / 2 for s in scale]
    kept = set()
    for key in free:
        inside = all(abs(rat(key[i]) - centre[i]) <= half[i] for i in range(3))
        if not inside:
            kept.add(key)
    return kept


def verdict_of(corridor, env, occupied, free):
    if env & occupied:
        return 'blocked'
    if corridor - occupied - free:
        return 'undecidable'
    return 'clear'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = []
    for rel, audit_name in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            report.append(dict(run=rel, status='missing evidence'))
            continue
        recorded = json.loads((AUDIT / audit_name).read_text(encoding='utf-8'))
        by_seq = {r['seq']: r for r in recorded}
        states = reconstruct(run)
        seg_target = {}
        for q, _, _ in states:
            if 'target' in q:
                seg_target[q['segment']] = q['target']
        rows = []
        for q, occupied, free in states:
            pos = q['position']
            target = q.get('target') or seg_target[q['segment']]
            horizon = float(q['horizon_m'])
            dx = [target[i] - pos[i] for i in range(3)]
            dist = sum(c * c for c in dx) ** .5
            scale = horizon / max(dist, 1e-9) if dist else 0.
            end = [pos[i] + dx[i] * scale for i in range(3)]
            corridor_i = segment_cells(pos, end)
            env_i = envelope(corridor_i)
            corridor = as_keys(corridor_i)
            env = as_keys(env_i)
            mine = verdict_of(corridor, env, occupied, free)
            ref = by_seq.get(q['sequence'], {})
            rows.append(dict(seq=q['sequence'], kind=q['kind'], sample=q.get('sample'),
                             verdict=mine,
                             recorded_gate=q['verdict'],
                             reference_v3=ref.get('supercover'),
                             reference_corridor_cells=ref.get('cor_c'),
                             my_corridor_cells=len(corridor_i),
                             corridor_cells_agree=(ref.get('cor_c') == len(corridor_i))))
        verdict_counts = {v: sum(1 for r in rows if r['verdict'] == v)
                          for v in ('clear', 'undecidable', 'blocked')}
        disagree_verdict = [r for r in rows if r['reference_v3'] and r['verdict'] != r['reference_v3']]
        disagree_cells = [r for r in rows if not r['corridor_cells_agree']]
        summary = dict(run=rel, queries=len(rows),
                       verdict_counts_mine=verdict_counts,
                       verdict_counts_reference={v: sum(1 for r in rows if r['reference_v3'] == v)
                                                 for v in ('clear', 'undecidable', 'blocked')},
                       verdict_agreement=sum(1 for r in rows if r['verdict'] == r['reference_v3']),
                       corridor_count_agreement=sum(1 for r in rows if r['corridor_cells_agree']),
                       verdict_disagreements=disagree_verdict[:20],
                       corridor_count_disagreements=disagree_cells[:20],
                       matches_recorded_gate=sum(1 for r in rows if r['verdict'] == r['recorded_gate']))
        report.append(summary)
        (OUT / (Path(rel).parent.name + '_' + Path(rel).name + '.json')).write_text(
            json.dumps(rows, indent=1), encoding='utf-8')
        print(json.dumps({k: v for k, v in summary.items()
                          if k not in ('verdict_disagreements', 'corridor_count_disagreements')},
                         indent=1), flush=True)
    (OUT / 'report.json').write_text(json.dumps(report, indent=1), encoding='utf-8')
    total = sum(r.get('queries', 0) for r in report)
    agree = sum(r.get('verdict_agreement', 0) for r in report)
    print(f'TOTAL queries={total} verdict_agreement={agree}')


if __name__ == '__main__':
    main()
