"""Frames where the stop clause fails while containment holds: which runs, which frames."""
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
ROOT = HERE.parent
from audit_supercover_gap import replay
from audit_exec_region import CASES, positions_of, ball_cells
from audit_monitor_lead import frames_of, in_force, stop_class

RENV, EPS = 0.4330, 0.208


def main():
    grand = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _o, _f, _c = replay(run)
        pos, sp, dh = frames_of(run, len(positions_of(run)))
        tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                     for q, occ, free in checks], key=lambda x: x[0])
        fidx = in_force(tl, len(pos))
        idxs = []
        for i in range(len(pos)):
            j = fidx[i]
            if j < 0:
                continue
            free, occ = tl[j][3], tl[j][2]
            cover = bool(ball_cells(pos[i], RENV + EPS) - free - occ)
            stop = stop_class(pos[i], dh[i], sp[i], free, occ, RENV + EPS)
            if stop != 0 and not cover:          # stop reaches unknown, ball does not
                idxs.append(i)
        idxs = np.asarray(idxs)
        print('%-24s extra %3d  frames %s' % (Path(rel).name, idxs.size,
              ('%d..%d median %d' % (idxs.min(), idxs.max(), int(np.median(idxs))) if idxs.size else '-')))
        grand.append(idxs.size)
    print('total extra', sum(grand))


if __name__ == '__main__':
    main()
