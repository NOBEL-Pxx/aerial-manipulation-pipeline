"""How much longer could the stop be before the certified ones stop being certified?

The stop clause uses c(v) = 0.47 v + v^2/5.7.  Two fixtures now bracket what the
controller actually travels: 0.1775 m at 0.35 m/s against 0.186 predicted,
0.3722 m at 0.70 m/s against 0.415 predicted.  So the law over-predicts by 8.5 mm
and 43 mm at the two measured speeds, i.e. it is conservative there.  The
question this audit answers is how much headroom each certified stop actually
has: for every withdrawn state, lengthen c(v) by delta and find the largest
delta that still certifies the sweep.  A stop whose tolerance is below the
fixture's disagreement is not evidence of a clear stop.

Output: results/stop_tolerance_20261121/summary.json
"""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay, CASES, tube                          # noqa: E402
from audit_contract_envelope import horizon_of, closure                        # noqa: E402
from audit_monitor_lead import frames_of, in_force                            # noqa: E402
from audit_exec_region import positions_of                                     # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/stop_tolerance_20261121'
RENV, EPS = 0.4330, 0.208
LOOKBACK = 240
DELTAS = np.arange(0, 0.601, 0.001)


def stop_class(pos, dhat, speed, free, occ, rc, extra=0.0):
    sweep = tube(pos, pos + dhat * (closure(speed) + extra), rc)
    if sweep & occ:
        return 2
    if not sweep <= free:
        return 1
    return 0


def tolerance(pos, dhat, speed, free, occ):
    """Largest extra stopping distance that keeps the sweep certified (m)."""
    rc = RENV + EPS
    ok = 0.0
    for d in DELTAS:
        if stop_class(pos, dhat, speed, free, occ, rc, extra=float(d)) != 0:
            return round(ok, 3)
        ok = float(d)
    return round(ok, 3)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _o, _f, _c = replay(run)
        pos, sp, dh = frames_of(run, len(positions_of(run)))
        tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                     for q, occ, free in checks], key=lambda x: x[0])
        fidx = in_force(tl, len(pos))
        for q, occ, free in checks:
            if not occ or (q.get('verdict') or '').lower() != 'clear':
                continue
            p, end, speed, dhat = horizon_of(q)
            from audit_supercover_gap import tube
            if not (tube(p, end, RENV + EPS) - occ - free):
                continue
            i0 = int(q['sample'])
            rec = dict(case=Path(rel).name, sample=i0, speed=round(speed, 3),
                       certified=stop_class(p, dhat, speed, free, occ, RENV + EPS) == 0,
                       tolerance_m=tolerance(p, dhat, speed, free, occ), earlier=None)
            # the most recent earlier frame with a certified stop, if any
            ok = np.zeros(len(pos), bool)
            for k in range(LOOKBACK + 1):
                i = i0 - k
                if i < 0:
                    break
                j = fidx[i]
                if j < 0:
                    continue
                ok[i] = stop_class(pos[i], dh[i], sp[i], tl[j][3], tl[j][2], RENV + EPS) == 0
            hit = np.flatnonzero(ok[max(0, i0 - LOOKBACK):i0])
            if hit.size:
                i = max(0, i0 - LOOKBACK) + int(hit[-1])
                j = fidx[i]
                rec['earlier'] = dict(frames=int(i0 - i), metres=round(float(np.linalg.norm(pos[i0] - pos[i])), 3),
                                      speed=round(float(sp[i]), 3),
                                      tolerance_m=tolerance(pos[i], dh[i], sp[i], tl[j][3], tl[j][2]))
            rows.append(rec)

    un = [r for r in rows if not r['certified']]
    ce = [r for r in rows if r['certified']]
    ea = [r for r in un if r['earlier']]
    summary = dict(
        rows=len(rows), withdrawn=int(len(un)), certified=int(len(ce)),
        fixture_travel=dict(v035=0.1775, model035=round(closure(0.35), 4),
                            v070=0.3722, model070=round(closure(0.70), 4),
                            model_minus_measured_035=round(closure(0.35) - 0.1775, 4),
                            model_minus_measured_070=round(closure(0.70) - 0.3722, 4)),
        certified_tolerance=[r['tolerance_m'] for r in ce],
        earlier_states=int(len(ea)), earlier_tolerance=[r['earlier']['tolerance_m'] for r in ea],
        counts=dict(certified_above_43mm=int(sum(1 for r in ce if r['tolerance_m'] > 0.043)),
                    earlier_above_43mm=int(sum(1 for r in ea if r['earlier']['tolerance_m'] > 0.043)),
                    earlier_above_0=int(sum(1 for r in ea if r['earlier']['tolerance_m'] > 0)),
                    certified_above_0=int(sum(1 for r in ce if r['tolerance_m'] > 0))),
        detail=rows)
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=1))
    print(json.dumps({k: v for k, v in summary.items() if k != 'detail'}, indent=1))


if __name__ == '__main__':
    main()
