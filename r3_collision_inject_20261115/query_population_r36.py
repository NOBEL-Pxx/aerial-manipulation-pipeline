"""Four-cell decision matrix over the 1,049 recorded CLEAR gate queries (r36).

The state-level matrix shows that, at the first r35 refusal state, geometry
does not change the verdict under either evidence policy.  This script asks
the complementary question over the whole recorded query population: how often
do the centre 3x3x3 block and the exact capsule-AABB predicate disagree when
the evidence policy is held fixed?

For every CLEAR query in the five recorded cases, the map visible to the gate
is reconstructed from map deltas strictly before the query (same replay as
audit_supercover_gap.py).  Four queries are then evaluated with the production
implementation: centre/exact x partial/strict.

Outputs results/policy_matrix_r36/query_population.json.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PAPER = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(PAPER))

import live_index  # noqa: E402
from audit_supercover_gap import CASES, replay  # noqa: E402

OUT = ROOT / 'results/policy_matrix_r36'
RADIUS = .4330
LATENCY = .467
DECEL = 2.85
LOOKAHEAD = .4


def ask(q, free, occ, exact, veto):
    idx = live_index.CellIndex()
    idx.free = set(free)
    idx.occupied = set(occ)
    r = idx.stop_certificate(q['position'], q['velocity'], radius=RADIUS,
                             latency=LATENCY, decel=DECEL, lookahead=LOOKAHEAD,
                             step=.02, unknown_vetoes=veto, exact=exact)
    return dict(verdict=r['verdict'], unknown=r['unknown_cells'],
                occupied=r['occupied_cells'], cells=r['cells'],
                first_offence_m=r['first_offence_m'])


def main():
    rows = []
    errors = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _, _, _ = replay(run)
        name = Path(rel).name
        for q, occ, free in checks:
            if (q.get('verdict') or '').lower() != 'clear':
                continue
            free = free - occ
            row = dict(case=name, seq=q['sequence'], speed=q.get('speed'))
            try:
                for geo, exact in [('centre', False), ('exact', True)]:
                    for pol, veto in [('partial', False), ('strict', True)]:
                        row[f'{geo}_{pol}'] = ask(q, free, occ, exact, veto)
            except Exception as exc:  # keep the run auditable, not silent
                errors.append(dict(case=name, seq=q['sequence'], error=repr(exc)))
                continue
            rows.append(row)

    def certified(cell):
        return cell['verdict'] == 'certified'

    summary = dict(
        schema='safety_gate_2x2_query_population_v1',
        cases=list(CASES),
        clear_queries=len(rows),
        errors=errors,
        counts={},
    )
    for geo in ('centre', 'exact'):
        for pol in ('partial', 'strict'):
            key = f'{geo}_{pol}'
            summary['counts'][key] = dict(
                certified=sum(1 for r in rows if certified(r[key])),
                refused=sum(1 for r in rows if not certified(r[key])),
            )
    summary['geometry_disagreement'] = dict(
        strict=sum(1 for r in rows
                   if certified(r['centre_strict']) != certified(r['exact_strict'])),
        partial=sum(1 for r in rows
                   if certified(r['centre_partial']) != certified(r['exact_partial'])),
    )
    summary['policy_disagreement'] = dict(
        centre=sum(1 for r in rows
                   if certified(r['centre_partial']) != certified(r['centre_strict'])),
        exact=sum(1 for r in rows
                  if certified(r['exact_partial']) != certified(r['exact_strict'])),
    )
    # The useful event for a physical branch: strict policies disagree.
    dis = [r for r in rows
           if certified(r['centre_strict']) != certified(r['exact_strict'])]
    summary['strict_disagreement_rows'] = [
        dict(case=r['case'], seq=r['seq'], speed=r['speed'],
             centre=r['centre_strict']['verdict'],
             exact=r['exact_strict']['verdict'],
             centre_unknown=r['centre_strict']['unknown'],
             exact_unknown=r['exact_strict']['unknown'],
             centre_first=r['centre_strict']['first_offence_m'],
             exact_first=r['exact_strict']['first_offence_m'])
        for r in dis[:40]]
    summary['strict_disagreement_total'] = len(dis)
    (OUT / 'query_population.json').write_text(
        json.dumps(dict(summary=summary, rows=rows), indent=1), encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
