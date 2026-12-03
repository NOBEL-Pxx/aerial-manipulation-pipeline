"""Where in the flight do the containment violations sit?  Read-only probe."""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import CASES, replay, tube
from audit_contract_envelope import horizon_of, closure
from audit_exec_region import CASES as FC, positions_of, ball_cells

ROOT = Path(__file__).resolve().parent.parent
RENV = 0.4330
EPS = 0.208


def main():
    for rel in FC:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _o, _f, _c = replay(run)
        pos = positions_of(run)
        n = len(pos)
        tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                     for q, occ, free in checks], key=lambda x: x[0])
        j = -1; k = 0
        viol = []
        first_valid = None
        for i in range(n):
            while k < len(tl) and tl[k][0] <= i:
                if tl[k][1] != 'blocked':
                    j = k
                k += 1
            if j < 0:
                continue
            if first_valid is None:
                first_valid = i
            if ball_cells(pos[i], RENV + EPS) - tl[j][2] - tl[j][3]:
                viol.append(i)
        viol = np.asarray(viol)
        rel_i = viol - (first_valid or 0) if viol.size else viol
        print(rel)
        print('  frames', n, 'first_valid', first_valid, 'violations', int(viol.size))
        if viol.size:
            print('  index: min %d  q25 %d  median %d  q75 %d  max %d of %d' %
                  (viol.min(), np.percentile(viol, 25), np.median(viol), np.percentile(viol, 75),
                   viol.max(), n))
            print('  in first 300 frames after first cert: %d of %d (%.0f%%)'
                  % ((rel_i <= 300).sum(), viol.size, 100 * (rel_i <= 300).mean()))
            print('  in first 600: %d  (last third of run: %d)'
                  % ((rel_i <= 600).sum(), (viol > n * 2 / 3).sum()))
        # withdrawal timing, for the same runs
        rows = []
        for q, occ, free in checks:
            if not occ or (q.get('verdict') or '').lower() != 'clear':
                continue
            p0, end, speed, dhat = horizon_of(q)
            if tube(p0, end, RENV + EPS) - occ - free:
                rows.append((int(q['sample']), int(q['sequence'])))
        if rows:
            a = np.asarray(rows)
            print('  withdrawals %d: frame min %d median %d max %d of %d'
                  % (len(rows), a[:, 0].min(), int(np.median(a[:, 0])), a[:, 0].max(), n))
    print()
    print('per-withdrawal lookback detail')
    s = json.loads((ROOT / 'results/monitor_lead_20261120/summary.json').read_text())
    for w in s['withdrawals']['detail']:
        if w['stop208'] != 0:
            lb = w['lookback'] or {}
            print('  %-22s seq %3d sample %5d speed %.2f stop208 %d stop400 %d lookback %s'
                  % (w['case'], w['seq'], w['sample'], w['speed'], w['stop208'], w['stop400'],
                     lb.get('frames')))


if __name__ == '__main__':
    main()
