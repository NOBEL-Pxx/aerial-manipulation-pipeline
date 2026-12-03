"""Continuous-time containment: does the body stay certified *between* frames?

A framewise audit samples at 60 Hz.  Between two samples the body centre travels
v*dt (16.7 mm at 1 m/s) while the certificate is unchanged, so a frame-level
pass says nothing about the segment.  This audit tests the segment itself: for
every consecutive pair inside one certificate, the capsule
    tube(p_i, p_{i+1}, r_env + eps)
must lie in the certificate's known-free set.  It also reports the per-frame
clearance against the Lipschitz budget v_max*dt/2, which is the cheap surrogate
a monitor would use if it could not afford the capsule test.

Output: results/continuous_time_20261121/summary.json
"""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay, tube, CELL                     # noqa: E402
from audit_exec_region import CASES, positions_of, ball_cells            # noqa: E402
from audit_monitor_lead import frames_of, in_force                       # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/continuous_time_20261121'
RENV, DT = 0.4330, 1.0 / 60.0
EPS = [0.0, 0.208]


def scan(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos, sp, dh = frames_of(run, len(positions_of(run)))
    n = len(pos)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = in_force(tl, n)
    out = dict(case=Path(rel).name, frames=int(n), segments_tested=0, max_speed=round(float(sp.max()), 4))
    for eps in EPS:
        seg_fail = 0; cell_fail = 0; tested = 0
        for i in range(n - 1):
            j = fidx[i]
            if j < 0 or fidx[i + 1] != j:
                continue                      # certificate changed between the samples
            free, occ = tl[j][3], tl[j][2]
            tested += 1
            cap = tube(pos[i], pos[i + 1], RENV + eps)
            if not cap <= free:
                seg_fail += 1
                if cap & occ:
                    cell_fail += 1
        key = ('eps_%.3f' % eps).replace('.', '_')
        out[key] = dict(segment_fail=seg_fail, segment_occupied=cell_fail, tested=tested)
        if eps == 0.0:
            out['segments_tested'] = tested
    # Lipschitz surrogate: frames whose clearance beats v_max*dt/2
    from audit_monitor_lead import trees
    cl = np.full(n, np.nan)
    tnf = None; tk = -2
    for i in range(n):
        j = fidx[i]
        if j < 0:
            continue
        if j != tk:
            tnf, _ = trees(tl[j][3], tl[j][2]); tk = j
        cl[i] = tnf.query(pos[i], k=1)[0] - RENV
    valid = ~np.isnan(cl)
    budget = sp.max() * DT / 2.0
    out['lipschitz_budget_m'] = round(float(budget), 4)
    out['frames_over_budget'] = int((valid & (cl > budget)).sum())
    out['frames_min_clearance'] = round(float(np.nanmin(cl)), 4)
    print(rel, out)
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = [scan(rel) for rel in CASES if (ROOT / rel / 'evidence.jsonl').exists()]
    tot = dict(segments_tested=sum(r['segments_tested'] for r in rows),
               eps_0_000_segment_fail=sum(r['eps_0_000']['segment_fail'] for r in rows),
               eps_0_208_segment_fail=sum(r['eps_0_208']['segment_fail'] for r in rows),
               eps_0_208_segment_occupied=sum(r['eps_0_208']['segment_occupied'] for r in rows))
    (OUT / 'summary.json').write_text(json.dumps(dict(runs=rows, dt=DT, renv=RENV, totals=tot), indent=1))
    print('totals', tot)


if __name__ == '__main__':
    main()
