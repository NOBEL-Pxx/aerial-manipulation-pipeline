"""Offline 2x2: corridor enumeration x ring geometry, on the recorded map states.

Four rules on the same rebuilt map at every recorded query:

  sample+impl   v2: 0.2 m samples, +-0.55 m rounded outward to +-1 lattice cell
  walk+impl     v3: cell-by-cell walk, same rounded ring            (must equal v2's
                                                                     ring, v3's walk)
  walk+doc      v4 at 0.55 m: walk, segment thickened by 0.55 m (the documented ring)
  sample+doc    v2's sampling with the documented ring              (new cell)

The point is not to add a fifth number but to separate the two factors: the v2/v3
closed-loop comparison changed both, so the 0.200 m it produced cannot be assigned
to either from that arm alone.

Read-only; no GPU.
"""
import json, sys
from pathlib import Path

sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
from guarded_inspection_factor import guarded_motion_evidence as gate_f
from guarded_inspection_v3 import guarded_motion_evidence as gate_v3
from audit_supercover_gap import CASES, replay

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/factorial_2x2_20261120'
CELL, RADIUS = .75, .55
ARMS = [('sample', 'impl'), ('walk', 'impl'), ('walk', 'doc'), ('sample', 'doc')]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            print('SKIP', rel)
            continue
        checks, _, _, _ = replay(run)
        for q, occ, free in checks:
            pos, tgt = q['position'], q['target']
            vel = q.get('velocity', [0., 0., 0.])
            out = dict(case=rel, seq=q['sequence'], recorded=q.get('verdict'))
            r3 = gate_v3(pos, tgt, vel, occ, free)
            out['v3'] = r3['verdict']
            out['env_v3'] = r3['total']
            out['occ_v3'] = r3['occupied']
            for cor, ring in ARMS:
                r = gate_f(pos, tgt, vel, occ, free, cell=CELL, radius=RADIUS,
                           corridor=cor, ring=ring)
                key = f"{cor}_{ring}"
                out[key] = r['verdict']
                out[f'env_{key}'] = r['total']
                out[f'occ_{key}'] = r['occupied']
                out[f'cor_{key}'] = r['corridor_total']
            rows.append(out)
        print(rel.split('/')[-1], 'done', flush=True)

    def agree(a, b):
        return sum(1 for r in rows if r[a] == r[b])

    total = dict(
        queries=len(rows),
        walk_impl_vs_v3=agree('walk_impl', 'v3'),
        sample_impl_vs_v3=agree('sample_impl', 'v3'),
        walk_doc_vs_v3=agree('walk_doc', 'v3'),
        sample_doc_vs_v3=agree('sample_doc', 'v3'),
        walk_doc_vs_sample_impl=agree('walk_doc', 'sample_impl'),
        corridor_identical_all=sum(1 for r in rows
                                   if r['cor_walk_impl'] == r['cor_walk_doc']
                                   == r['cor_sample_impl'] == r['cor_sample_doc']),
        env_mean={k: sum(r[f'env_{k}'] for r in rows) / max(len(rows), 1)
                  for k in ('v3', 'sample_impl', 'walk_impl', 'walk_doc', 'sample_doc')},
    )
    (OUT / 'offline.json').write_text(json.dumps(dict(total=total, rows=rows), indent=1))
    print('TOTAL', json.dumps(total, indent=1))

    flips = [r for r in rows
             if len({r['sample_impl'], r['walk_impl'], r['walk_doc'], r['sample_doc']}) > 1]
    print('queries where the four cells disagree', len(flips))
    for r in flips[:10]:
        print(' ', r['case'].split('/')[-1], r['seq'], r['recorded'], r['sample_impl'],
              r['walk_impl'], r['walk_doc'], r['sample_doc'],
              'env', r['env_sample_impl'], r['env_walk_doc'], 'occ', r['occ_sample_impl'],
              r['occ_walk_doc'])


if __name__ == '__main__':
    main()
