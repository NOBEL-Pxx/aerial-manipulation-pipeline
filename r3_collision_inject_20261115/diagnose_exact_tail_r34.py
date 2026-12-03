"""Localize and classify the two single-call latency outliers.

The r33 operating-radius benchmark reported 282.6 ms on one base-radius
interval (unseen_v4_cell) and 67.4 ms on one base-radius stop query
(unseen_guarded).  At the larger 0.641 m radius the same frames were fast, so
candidate count alone cannot explain them.  This script re-runs those two
scans, records wall and process CPU time per call, and reports calls above
5 ms, so a host scheduling delay can be separated from geometric work.
"""
from pathlib import Path
import json
import sys
import time

import numpy as np

PAPER = Path(__file__).resolve().parent
sys.path.insert(0, str(PAPER))
from audit_supercover_gap import replay
from audit_exec_region import positions_of
from audit_monitor_lead import frames_of
from audit_handover import permit_index, RENV, EPS
from audit_contract_envelope import closure
from exact_geometry import capsule_hits, candidate_centres

ROOT = PAPER.parent
OUT = ROOT / 'results/exact_tail_r34'
INTERVAL_RUN = 'results/second_gate_v4_20261120/unseen_v4_cell'
STOP_RUN = 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'


def timeline(run):
    checks, _o, _f, _c = replay(run)
    n = len(positions_of(run))
    pos, sp, dh = frames_of(run, n)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    return n, pos, sp, dh, permit_index(tl, n), tl


def timed(pts, radius, free, occ):
    c0, p0 = time.perf_counter(), time.process_time()
    r = capsule_hits(pts, radius, free, occ)
    c1, p1 = time.perf_counter(), time.process_time()
    return (c1 - c0) * 1e3, (p1 - p0) * 1e3, r


def interval_reps(rel, reps=3):
    n, pos, sp, dh, fidx, tl = timeline(ROOT / rel)
    rows = []
    for rep in range(reps):
        slow = []
        walls = []
        for i in range(n - 1):
            j = fidx[i]
            if j < 0:
                continue
            pts = np.vstack([pos[i], pos[i + 1]])
            wall, cpu, r = timed(pts, RENV, tl[j][3], tl[j][2])
            walls.append(wall)
            if wall > 5.0:
                slow.append(dict(rep=rep, interval=i, wall_ms=round(wall, 3),
                                 cpu_ms=round(cpu, 3), r_cells=r['cells'],
                                 unknown=r['unknown'], occupied=r['occupied'],
                                 displacement_m=round(float(np.linalg.norm(pos[i + 1] - pos[i])), 6)))
        rows.append(dict(rep=rep, n=len(walls),
                         p99_ms=round(float(np.percentile(walls, 99)), 4),
                         max_ms=round(float(np.max(walls)), 4),
                         slow=slow))
    return rows


def stop_reps(rel, reps=3):
    n, pos, sp, dh, fidx, tl = timeline(ROOT / rel)
    rows = []
    for rep in range(reps):
        slow = []
        walls = []
        for i in range(n):
            j = fidx[i]
            if j < 0:
                continue
            stop_end = pos[i] + dh[i] * closure(max(float(sp[i]), 0.0))
            pts = np.vstack([pos[i], stop_end])
            wall, cpu, r = timed(pts, RENV, tl[j][3], tl[j][2])
            walls.append(wall)
            if wall > 5.0:
                slow.append(dict(rep=rep, frame=i, wall_ms=round(wall, 3),
                                 cpu_ms=round(cpu, 3), r_cells=r['cells'],
                                 unknown=r['unknown'], occupied=r['occupied'],
                                 stop_len_m=round(float(np.linalg.norm(stop_end - pos[i])), 6),
                                 speed_m_s=round(float(sp[i]), 6)))
        rows.append(dict(rep=rep, n=len(walls),
                         p99_ms=round(float(np.percentile(walls, 99)), 4),
                         max_ms=round(float(np.max(walls)), 4),
                         slow=slow))
    return rows


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    capsule_hits(np.array([[0., 0., 0.], [0., .1, 0.]]), RENV, set(), set())
    result = dict(
        schema='exact_tail_diagnosis_v1',
        interval_case=INTERVAL_RUN,
        stop_case=STOP_RUN,
        criterion_ms=5.0,
        interval=interval_reps(INTERVAL_RUN),
        stop=stop_reps(STOP_RUN),
        note='wall and process CPU measured around each compiled call; >5 ms retained',
    )
    (OUT / 'summary.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))

if __name__ == '__main__':
    main()
