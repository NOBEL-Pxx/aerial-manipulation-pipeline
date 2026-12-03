"""Where the 943 containment failures sit, in time and in direction.

The executed-region audit (audit_exec_region.py) reports how many frames lose cover
of the inflated body ball.  This audit asks two questions of the same frames that the
count cannot answer: when in the flight do they occur, and which way does the missing
evidence lie relative to the body?

For each frame, the certificate in force is the last non-blocked certificate issued
before it.  Violating frames are those whose body ball of radius r_env + EPS has cells
that are neither known-free nor known-occupied.  The cells that are missing are then
projected on the velocity (positive = ahead of the body) and on +z.

Output: results/violation_geometry_20261121/summary.json
"""
import json, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
ROOT = HERE.parent
from audit_supercover_gap import replay          # noqa: E402
from audit_exec_region import CASES, positions_of, ball_cells   # noqa: E402

RENV = 0.4330
EPS = 0.208
DT = 1.0 / 60.0
OUT = ROOT / 'results' / 'violation_geometry_20261121'


def decompose(rel):
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos = positions_of(run)
    n = len(pos)
    vel = np.zeros_like(pos)
    vel[1:-1] = (pos[2:] - pos[:-2]) / (2 * DT)
    vel[0] = (pos[1] - pos[0]) / DT
    vel[-1] = (pos[-1] - pos[-2]) / DT
    sp = np.linalg.norm(vel, axis=1)
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    j, k = -1, 0
    first_valid = None
    idx, behind, ahead, along_b, along_a, up_b, up_a = [], [], [], [], [], [], []
    for i in range(n):
        while k < len(tl) and tl[k][0] <= i:
            if tl[k][1] != 'blocked':
                j = k
            k += 1
        if j < 0:
            continue
        if first_valid is None:
            first_valid = i
        miss = ball_cells(pos[i], RENV + EPS) - tl[j][3] - tl[j][2]
        if not miss:
            continue
        idx.append(i)
        u = vel[i] / max(sp[i], 1e-6)
        off = np.asarray(sorted(miss), float) - pos[i]
        along = float((off @ u).mean())
        up = float((off @ np.array([0., 0., 1.])).mean())
        if along < 0:
            behind.append(i); along_b.append(along); up_b.append(up)
        else:
            ahead.append(i); along_a.append(along); up_a.append(up)
    idx = np.asarray(idx)
    return dict(
        case=Path(rel).name, frames=n,
        first_certificate_frame=first_valid,
        violations=int(idx.size),
        frame_quantiles={str(q): int(np.percentile(idx, q)) for q in (0, 25, 50, 75, 100)},
        within_300_frames_of_first_certificate=int((idx - (first_valid or 0) <= 300).sum()),
        in_last_third=int((idx > n * 2 / 3).sum()),
        behind_only=int(len(behind)), ahead_only=int(len(ahead)),
        behind_mean_along_m=round(float(np.mean(along_b)), 3) if behind else None,
        behind_mean_up_m=round(float(np.mean(up_b)), 3) if behind else None,
        ahead_mean_along_m=round(float(np.mean(along_a)), 3) if ahead else None,
        ahead_max_along_m=round(float(np.max(along_a)), 3) if ahead else None)


def main():
    rows = [decompose(rel) for rel in CASES if (ROOT / rel / 'evidence.jsonl').exists()]
    tot = dict(
        frames=int(sum(r['frames'] for r in rows)),
        violations=int(sum(r['violations'] for r in rows)),
        behind_only=int(sum(r['behind_only'] for r in rows)),
        ahead_only=int(sum(r['ahead_only'] for r in rows)),
        within_300=int(sum(r['within_300_frames_of_first_certificate'] for r in rows)),
        in_last_third=int(sum(r['in_last_third'] for r in rows)),
        eps=EPS, r_env=RENV)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'summary.json').write_text(json.dumps(dict(
        radius=EPS,
        note=('violations are counted over the frames the executed-region audit counts, '
              '30,636 frames with a certificate in force; the raw frame totals here are '
              '32,526 and are given per run only as the denominators of the frame indices'),
        runs=rows, totals=tot), indent=1))
    for r in rows:
        print('%-24s %5d frames %4d viol  q50 %5d  300f %4d  last-third %3d  behind %4d  ahead %4d'
              % (r['case'], r['frames'], r['violations'], r['frame_quantiles']['50'],
                 r['within_300_frames_of_first_certificate'], r['in_last_third'],
                 r['behind_only'], r['ahead_only']))
    print('total', tot)
    print('written', OUT / 'summary.json')


if __name__ == '__main__':
    main()
