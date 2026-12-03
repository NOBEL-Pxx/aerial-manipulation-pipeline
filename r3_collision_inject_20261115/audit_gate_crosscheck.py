"""Blind audit: a second gate, written independently, judged against the deployed one.

Three rules on the same rebuilt map state at every recorded query:

  v3      the deployed gate, recomputed (supercover corridor + 27-offset envelope)
  v4R     the independent gate at the documented radius (0.55 m slab dilation)
  v4C     the independent gate at one cell per axis (0.75 m slab dilation)

v4C exists to separate two causes of disagreement: the arithmetic of the coverage
test, and the fact that v3's 27-point offset set, at radius 0.55 m on a 0.75 m
lattice, rounds each axis outward to a whole cell. The recorded verdict is the
fourth column.

Read-only on the recorded runs; no GPU, no controller import.
"""
import json, sys
from pathlib import Path

sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
from guarded_inspection_v3 import guarded_motion_evidence as gate_v3
from guarded_inspection_v4 import guarded_motion_evidence as gate_v4
from audit_supercover_gap import CASES, replay

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/gate_crosscheck_v4_20261120'
CELL, RADIUS = .75, .55


def call(gate, q, occ, free, radius):
    pos = q['position']; tgt = q['target']; vel = q.get('velocity', [0., 0., 0.])
    if radius is None:
        return gate(pos, tgt, vel, occ, free)
    return gate(pos, tgt, vel, occ, free, cell=CELL, radius=radius)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows, per_case = [], []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            print('SKIP', rel); continue
        checks, occ_f, free_f, _ = replay(run)
        case = dict(case=rel, queries=len(checks), agree_v3=0, agree_v4R=0, agree_v4C=0,
                    flip_v4R={}, flip_v4C={}, corridor_same=0)
        for q, occ, free in checks:
            recorded = q.get('verdict')
            pos, tgt, vel = q['position'], q['target'], q.get('velocity', [0., 0., 0.])
            r3 = gate_v3(pos, tgt, vel, occ, free)
            r4 = call(gate_v4, q, occ, free, RADIUS)
            r4c = call(gate_v4, q, occ, free, CELL)
            case['agree_v3'] += r3['verdict'] == recorded
            case['agree_v4R'] += r4['verdict'] == recorded
            case['agree_v4C'] += r4c['verdict'] == recorded
            case['corridor_same'] += r3['corridor_total'] == r4['corridor_total']
            for tag, r in (('R', r4), ('C', r4c)):
                if r['verdict'] != r3['verdict']:
                    key = f"{r3['verdict']}->{r['verdict']}"
                    d = case['flip_v4R'] if tag == 'R' else case['flip_v4C']
                    d[key] = d.get(key, 0) + 1
            rows.append(dict(case=rel, seq=q['sequence'], recorded=recorded,
                             v3=r3['verdict'], v4R=r4['verdict'], v4C=r4c['verdict'],
                             corridor_v3=r3['corridor_total'], corridor_v4=r4['corridor_total'],
                             env_v3=r3['total'], env_v4R=r4['total'], env_v4C=r4c['total'],
                             occ_v3=r3['occupied'], occ_v4R=r4['occupied'], occ_v4C=r4c['occupied']))
        print(rel.split('/')[-1], 'n', case['queries'],
              'agree v3/v4R/v4C', case['agree_v3'], case['agree_v4R'], case['agree_v4C'],
              'corridor same', case['corridor_same'],
              'flipsR', case['flip_v4R'], 'flipsC', case['flip_v4C'], flush=True)
        per_case.append(case)
    total = dict(queries=len(rows),
                 agree_v3=sum(c['agree_v3'] for c in per_case),
                 agree_v4R=sum(c['agree_v4R'] for c in per_case),
                 agree_v4C=sum(c['agree_v4C'] for c in per_case),
                 corridor_same=sum(c['corridor_same'] for c in per_case),
                 env_mean_v3=sum(r['env_v3'] for r in rows) / max(len(rows), 1),
                 env_mean_v4R=sum(r['env_v4R'] for r in rows) / max(len(rows), 1),
                 env_mean_v4C=sum(r['env_v4C'] for r in rows) / max(len(rows), 1))
    (OUT / 'report.json').write_text(json.dumps(dict(total=total, cases=per_case,
                                                    rows=rows), indent=1))
    print('TOTAL', total)
    # rows where any rule disagrees, for the narrative
    diff = [r for r in rows if len({r['recorded'], r['v3'], r['v4R'], r['v4C']}) > 1]
    print('queries with any disagreement', len(diff))
    for r in diff[:12]:
        print(' ', r['case'].split('/')[-1], r['seq'], r['recorded'], r['v3'], r['v4R'], r['v4C'],
              'env', r['env_v3'], r['env_v4R'], r['env_v4C'], 'occ', r['occ_v3'], r['occ_v4R'], r['occ_v4C'])


if __name__ == '__main__':
    main()
