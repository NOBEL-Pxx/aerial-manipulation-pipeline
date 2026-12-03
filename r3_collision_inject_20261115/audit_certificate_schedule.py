"""Verify frame-boundary atomic certificate-effective semantics on all five runs.

A prospective certificate recorded with sample=i is computed before physics step
i -> i+1. It is therefore the certificate in force for that entire interval.
Its successor, first visible at sample=j, cannot act before interval j -> j+1.
There is no intra-frame handover in the logged discrete scheduler. This audit
checks those identities directly rather than assuming them in the manuscript.
"""
import hashlib, json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay, tube
from audit_exec_region import CASES, positions_of
from audit_monitor_lead import frames_of
from audit_handover import permit_index, RENV, EPS, DT

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results' / 'certificate_schedule_r29'


def scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos, _sp, _dh = frames_of(run, len(positions_of(run)))
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    raw = permit_index(tl, len(pos))
    boundaries = []
    violations = []
    switch_intervals = 0
    non_boundary = []
    old_fail = 0
    successor_premature_pass = 0
    for i in range(len(pos)-1):
        old = int(raw[i]); new = int(raw[i+1])
        if old < 0:
            continue
        if new != old:
            switch_intervals += 1
            # The successor first appears at i+1: its effective interval starts
            # at i+1 -> i+2, not inside the interval being checked.
            if new >= 0 and tl[new][0] != i+1:
                non_boundary.append(dict(interval=[i, i+1], old=old, new=new,
                                         successor_sample=tl[new][0]))
            capsule = tube(pos[i], pos[i+1], RENV)
            outside = capsule - tl[old][3]
            if outside:
                old_fail += 1
                rec = dict(interval=[i, i+1], old_certificate=old,
                           old_effective_sample=tl[old][0],
                           successor_certificate=new,
                           successor_effective_sample=None if new < 0 else tl[new][0],
                           old_interval=[i*DT, (i+1)*DT],
                           successor_interval_start=None if new < 0 else (i+1)*DT,
                           step_mm=float(np.linalg.norm(pos[i+1]-pos[i])*1000),
                           outside_cells=len(outside))
                # Conservative penetration estimate over cell centers, using
                # the same enclosing capsule test as the original audit.
                rec['outside_cell_centers'] = [list(map(float, x)) for x in sorted(outside)[:20]]
                violations.append(rec)
                if new >= 0 and capsule <= tl[new][3]:
                    successor_premature_pass += 1
            boundaries.append(dict(interval=[i, i+1], old=old, new=new,
                                   old_sample=tl[old][0],
                                   new_sample=None if new < 0 else tl[new][0]))
    return dict(case=Path(rel).name, frames=len(pos), certificates=len(tl),
                switch_intervals=switch_intervals,
                non_boundary_switches=non_boundary,
                old_certificate_eps0_failures=old_fail,
                old_failures_whose_successor_would_pass=successor_premature_pass,
                violations=violations)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = [scan(rel) for rel in CASES if (ROOT/rel/'evidence.jsonl').exists()]
    schedule = dict(
        rule="certificate(sample=i) is effective atomically for interval i->i+1",
        successor_rule="certificate(sample=i+1) first governs interval i+1->i+2",
        interval_split_required=False,
        wall_clock_effective_timestamps_in_historical_logs=False,
        interpretation="a verified discrete-scheduler coverage failure, not a measured collision or a wall-clock timing claim",
        totals=dict(runs=len(rows),
                    switch_intervals=sum(r['switch_intervals'] for r in rows),
                    non_boundary_switches=sum(len(r['non_boundary_switches']) for r in rows),
                    old_certificate_eps0_failures=sum(r['old_certificate_eps0_failures'] for r in rows),
                    old_failures_whose_successor_would_pass=sum(r['old_failures_whose_successor_would_pass'] for r in rows)),
        runs=rows)
    (OUT/'summary.json').write_text(json.dumps(schedule, indent=1), encoding='utf-8')
    print(json.dumps(schedule['totals'], indent=1))

if __name__ == '__main__':
    main()
