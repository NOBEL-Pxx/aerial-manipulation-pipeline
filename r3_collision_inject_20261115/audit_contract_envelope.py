"""Does the body, once its envelope and its tracking offset are added, still sit in known-free space?

The contract charged the tube as x' + eps (centre plus the tracking offset). The
reviewer's objection is that this leaves the body envelope r_env out of the
known-free containment clause: a vehicle whose centre has 0.208 m of free space
around it can still have 0.641 m of body-plus-error reaching into unknown.

This audit walks every recorded query and asks two separate questions, both at
cell resolution in the gate's own lattice (a cell is a point obstacle at its
centre, the convention the whole gate uses):

  cover   - is every cell within r_env + eps of the commanded path free?
            (known-free containment of body + tracking tube)
  sweep   - does the stop sweep, from *every* station along the horizon and along
            the query's own velocity by the fitted brake, touch an occupied cell?
            (the primary obligation: an intersection test, not a distance sign)

eps is charged three ways: 0, the 15 mm terminal residual, and the measured
0.208 m cross-track tube. Reported per recorded verdict, plus the cell counts
that fail, so the cost of the corrected clause is a number rather than an opinion.

Output: results/contract_envelope_20261120/summary.json
"""
import json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import CASES, replay, tube       # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/contract_envelope_20261120'
RENV = 0.4330
EPS = {'zero': 0.0, 'terminal': 0.015, 'dynamic': 0.208,
       'wide': 0.400, 'inclusive': 1.200}
STEP = 0.02


def closure(v):
    return 0.47 * v + v * v / 5.7


def horizon_of(q):
    pos = np.asarray(q['position'], float)
    tgt = np.asarray(q['target'], float)
    vel = np.asarray(q.get('velocity', [0., 0., 0.]), float)
    delta = tgt - pos
    distance = float(np.linalg.norm(delta))
    speed = float(np.linalg.norm(vel))
    braking = max(speed, 0.5) * 0.4 + max(speed, 0.5) ** 2 / 3.0
    horizon = min(distance, 0.6 + braking)
    dhat = (vel / speed) if speed > 1e-3 else delta / max(distance, 1e-9)
    return pos, pos + delta * (horizon / max(distance, 1e-9)), speed, dhat


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            print('missing', rel)
            continue
        checks, _, _, _ = replay(run)
        name = Path(rel).name
        for q, occ, free in checks:
            if not occ:
                continue
            pos, end, speed, dhat = horizon_of(q)
            brake = closure(speed)
            r = dict(case=name, seq=q['sequence'], verdict=q.get('verdict'),
                     speed=round(speed, 3), brake=round(brake, 3))
            for key, eps in EPS.items():
                rc = RENV + eps
                cover = tube(pos, end, rc)
                sweep = tube(pos, end + dhat * brake, rc)
                end_sweep = tube(end, end + dhat * brake, rc)
                r[key] = dict(
                    cover_cells=len(cover),
                    cover_missing=len(cover - occ - free),
                    cover_occ=len(cover & occ),
                    sweep_occ=len(sweep & occ),
                    sweep_missing=len(sweep - occ - free),
                    end_sweep_occ=len(end_sweep & occ))
            rows.append(r)

    summary = dict(queries=len(rows), env=RENV, eps=EPS,
                   by_verdict={}, failures={})
    for v in ('clear', 'blocked', 'undecidable'):
        sub = [r for r in rows if (r['verdict'] or '').lower() == v]
        if not sub:
            continue
        summary['by_verdict'][v] = dict(
            queries=len(sub),
            cover_missing={k: sum(1 for r in sub if r[k]['cover_missing'] > 0) for k in EPS},
            cover_occ={k: sum(1 for r in sub if r[k]['cover_occ'] > 0) for k in EPS},
            sweep_occ={k: sum(1 for r in sub if r[k]['sweep_occ'] > 0) for k in EPS},
            end_sweep_occ={k: sum(1 for r in sub if r[k]['end_sweep_occ'] > 0) for k in EPS})
    for k in EPS:
        summary['failures'][k] = dict(
            cover_missing=sum(1 for r in rows if r[k]['cover_missing'] > 0),
            cover_occ=sum(1 for r in rows if r[k]['cover_occ'] > 0),
            sweep_occ=sum(1 for r in rows if r[k]['sweep_occ'] > 0),
            end_sweep_occ=sum(1 for r in rows if r[k]['end_sweep_occ'] > 0),
            cover_missing_cells=sum(r[k]['cover_missing'] for r in rows),
            sweep_occ_cells=sum(r[k]['sweep_occ'] for r in rows))
    summary['worst_rows'] = [
        dict(case=r['case'], seq=r['seq'], verdict=r['verdict'],
             cover_missing=r['dynamic']['cover_missing'],
             sweep_occ=r['dynamic']['sweep_occ'],
             end_sweep_occ=r['dynamic']['end_sweep_occ'])
        for r in sorted(rows, key=lambda x: -x['dynamic']['cover_missing'])[:8]]
    (OUT / 'summary.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1),
                                      encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
