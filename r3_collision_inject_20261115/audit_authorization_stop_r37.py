"""R37: per-query ledger for the two exact-volume predicates.

The 532 refusals in Sec. V-G and the 164 refusals in Sec. V-H are not the same
object.  For every recorded CLEAR query this script evaluates:

* authorization horizon: exact capsule from the current position to the
  endpoint of the gate's permit horizon (no lookahead, no braking extension);
* stop query: exact capsule over the predictive stop line with lookahead 0.4 s,
  latency 0.467 s, decel 2.85 m/s2, strict unknown veto.

The output is a 2x2 cross-table plus per-query rows.  No claim that a passing
stop query implies a passing authorization is made or tested here beyond the
table.
"""
from pathlib import Path
import json
import sys

import numpy as np

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
PAPER = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(PAPER))

from audit_supercover_gap import CASES, replay
from audit_contract_volume import candidate_cells, hits, RENV
from audit_contract_envelope import closure, horizon_of
import live_index

RADIUS = 0.433
LATENCY = 0.467
DECEL = 2.85
LOOKAHEAD = 0.4


def stop_ask(q, free, occ):
    idx = live_index.CellIndex()
    idx.free = set(free)
    idx.occupied = set(occ)
    r = idx.stop_certificate(q['position'], q['velocity'], radius=RADIUS,
                             latency=LATENCY, decel=DECEL, lookahead=LOOKAHEAD,
                             step=.02, unknown_vetoes=True, exact=True)
    return dict(verdict=r['verdict'], unknown=int(r['unknown_cells']),
                occupied=int(r['occupied_cells']), cells=int(r['cells']),
                first_offence_m=r['first_offence_m'],
                brake_m=r.get('brake_m'))


rows = []
for rel in CASES:
    run = ROOT / rel
    if not (run / 'evidence.jsonl').exists():
        continue
    checks, _, _, _ = replay(run)
    case = Path(rel).name
    for q, occ_q, free_q in checks:
        if (q.get('verdict') or '').lower() != 'clear':
            continue
        free = set(free_q) - set(occ_q)
        pos, end, speed, dhat = horizon_of(q)
        brake = closure(speed)
        cells = candidate_cells(np.stack([pos, end, end + dhat * brake]).min(axis=0),
                                np.stack([pos, end, end + dhat * brake]).max(axis=0),
                                RENV)
        auth_unknown, auth_occupied, _ = hits(pos, end, free, occ_q, RENV, cells)
        auth_refused = auth_unknown > 0 or auth_occupied > 0
        s = stop_ask(q, free, occ_q)
        stop_refused = s['verdict'] != 'certified'
        rows.append(dict(case=case, seq=int(q['sequence']),
                         auth_refused=bool(auth_refused),
                         auth_unknown=int(auth_unknown),
                         auth_occupied=int(auth_occupied),
                         auth_horizon_m=float(np.linalg.norm(end - pos)),
                         auth_brake_m=float(brake),
                         stop_refused=bool(stop_refused),
                         stop_verdict=s['verdict'],
                         stop_unknown=s['unknown'],
                         stop_occupied=s['occupied'],
                         stop_cells=s['cells'],
                         stop_brake_m=s['brake_m'],
                         speed_m_s=float(speed)))
        if len(rows) % 200 == 0:
            print('rows', len(rows), flush=True)

counts = {}
for a in (False, True):
    for s in (False, True):
        counts[f'auth_{int(a)}_stop_{int(s)}'] = sum(
            1 for r in rows if r['auth_refused'] == a and r['stop_refused'] == s)
summary = dict(
    schema='authorization_vs_stop_query_ledger_v1',
    clear_queries=len(rows),
    scope=('authorization=exact capsule from current position to the gate horizon endpoint, '
           'radius 0.433 m, current map, no lookahead; '
           'stop=exact strict predictive stop query, lookahead 0.4 s, latency 0.467 s, decel 2.85 m/s2'),
    counts=counts,
    auth_refused=sum(1 for r in rows if r['auth_refused']),
    auth_passed=sum(1 for r in rows if not r['auth_refused']),
    stop_refused=sum(1 for r in rows if r['stop_refused']),
    stop_passed=sum(1 for r in rows if not r['stop_refused']),
    both_pass=counts['auth_0_stop_0'],
    auth_fail_stop_pass=counts['auth_1_stop_0'],
    auth_pass_stop_fail=counts['auth_0_stop_1'],
    both_fail=counts['auth_1_stop_1'],
    conclusion=('the 532 and 164 counts are different predicates on different swept objects; '
                'a passing stop query does not imply a passing authorization horizon'),
)
out = ROOT / 'results/authorization_stop_r37'
out.mkdir(exist_ok=True)
(out / 'ledger.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1), encoding='utf-8')
print(json.dumps(summary, indent=2))
