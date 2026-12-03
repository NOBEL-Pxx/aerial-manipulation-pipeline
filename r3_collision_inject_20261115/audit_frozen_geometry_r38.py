"""Independent re-run of both predicates on frozen, standalone map snapshots.

This audit does not import the historical replay or touch a live index.  It
reads each snapshot file, verifies its hash, and asks the production
CellIndex both the 3x3x3 and exact predicate on exactly the same labels.
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
sys.path.insert(0, str(ROOT))
import live_index  # noqa: E402

SNAP = ROOT / 'results/frozen_geometry_r38'
OUT = SNAP / 'audit.json'
RADIUS = .433
LATENCY = .467
DECEL = 2.85
LOOKAHEAD = .4


def ask(snap, exact):
    idx = live_index.CellIndex()
    idx.free = {tuple(map(float, x)) for x in snap['free']}
    idx.occupied = {tuple(map(float, x)) for x in snap['occupied']}
    r = idx.stop_certificate(snap['position'], snap['velocity'],
                             radius=RADIUS, latency=LATENCY, decel=DECEL,
                             lookahead=LOOKAHEAD, step=.02,
                             unknown_vetoes=True, exact=exact)
    return dict(verdict=r['verdict'], unknown=r['unknown_cells'],
                occupied=r['occupied_cells'], cells=r['cells'],
                first_offence_m=r['first_offence_m'])


def main():
    man = json.loads((SNAP / 'manifest.json').read_text(encoding='utf-8'))
    expected = {
        (r['case'], r['seq']): r for r in
        json.loads((ROOT / 'results/policy_matrix_r36/query_population.json')
                   .read_text(encoding='utf-8'))['rows']
    }
    rows = []
    for rec in man['rows']:
        path = SNAP / rec['file']
        raw = path.read_bytes()
        sha = hashlib.sha256(raw).hexdigest()
        if sha != rec['sha256']:
            raise ValueError(f'hash mismatch: {path}')
        snap = json.loads(raw)
        centre = ask(snap, False)
        exact = ask(snap, True)
        exp = expected[(rec['case'], rec['seq'])]['centre_strict']
        exp_e = expected[(rec['case'], rec['seq'])]['exact_strict']
        reproduced = (
            centre['verdict'] == exp['verdict'] and
            centre['unknown'] == exp['unknown'] and
            centre['cells'] == exp['cells'] and
            exact['verdict'] == exp_e['verdict'] and
            exact['unknown'] == exp_e['unknown'] and
            exact['cells'] == exp_e['cells']
        )
        rows.append(dict(case=rec['case'], seq=rec['seq'],
                         sha256=sha, reproduced=reproduced,
                         centre=centre, exact=exact,
                         expected_centre=exp, expected_exact=exp_e,
                         disagreement=(centre['verdict'] == 'certified') !=
                                      (exact['verdict'] == 'certified')))
    n = len(rows)
    out = dict(schema='frozen_geometry_audit_v1',
               snapshots=n,
               reproduced=sum(1 for r in rows if r['reproduced']),
               disagreements=sum(1 for r in rows if r['disagreement']),
               cases=sorted({r['case'] for r in rows}),
               rows=rows,
               scope=(f'{n} frozen states selected from all five source cases; '
                      'this is a reproducibility sample of the 803 historical '
                      'disagreements, not an independent field capture'))
    OUT.write_text(json.dumps(out, indent=1), encoding='utf-8')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
