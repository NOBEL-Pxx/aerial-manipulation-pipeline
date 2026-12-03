"""Which way does the missing evidence lie?  Read-only probe, no output written.

For each frame whose inflated body ball leaves the certificate's free set, take the
cells that are missing (ball - free - occ) and project their offsets on the velocity
and on +z.  A lag story predicts a negative along-velocity component (the cells sit
behind the body); a margin-at-the-frontier story predicts side/up/front components.
"""
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay, CELL
from audit_exec_region import CASES as FC, positions_of, ball_cells

ROOT = Path(__file__).resolve().parent.parent
RENV, EPS, DT = 0.4330, 0.208, 1.0 / 60.0


def main():
    tot = dict(frames=0, behind_only=0, mixed=0, ahead_only=0)
    for rel in FC:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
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
        j = -1; k = 0
        behind, side_up, rows = 0, 0, []
        for i in range(n):
            while k < len(tl) and tl[k][0] <= i:
                if tl[k][1] != 'blocked':
                    j = k
                k += 1
            if j < 0:
                continue
            miss = ball_cells(pos[i], RENV + EPS) - tl[j][3] - tl[j][2]
            if not miss:
                continue
            u = vel[i] / max(sp[i], 1e-6)
            off = np.asarray(sorted(miss), float) - pos[i]
            along = off @ u
            up = off @ np.array([0., 0., 1.])
            rows.append((i, len(miss), float(along.mean()), float(along.max()), float(up.mean())))
            if along.max() < 0:
                behind += 1
            elif along.min() > 0:
                side_up += 1
        rows = np.asarray(rows)
        print(rel)
        print('  violating frames %d; missing cells per frame median %.0f' % (len(rows), np.median(rows[:, 1])))
        print('  along-velocity mean %.3f (median of per-frame means %.3f), max %.3f'
              % (rows[:, 2].mean(), np.median(rows[:, 2]), rows[:, 3].max()))
        print('  upward mean %.3f' % rows[:, 4].mean())
        print('  frames whose missing set is entirely behind: %d (%.0f%%); entirely ahead: %d'
              % (behind, 100 * behind / len(rows), side_up))
        tot['frames'] += len(rows); tot['behind_only'] += behind; tot['ahead_only'] += side_up
    print(tot)


if __name__ == '__main__':
    main()
