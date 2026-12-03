"""Does the stop condition hold along the authorised horizon, or only at its end?

Obligation (A) in the paper charges the braking distance once, at x_{t+H}. A
revocation can arrive anywhere inside [t, t+H], so the conservative form charges it
at every station. This audit evaluates that conservative form on every recorded
authorisation: for each logged query it walks the horizon in 0.1 m stations and asks
whether the nearest occupied cell is at least r_env + c(v) away, with
c(v) = 0.47 v + v^2/5.7 (the measured closure) and r_env the body reach. The
endpoint-only reading is reported next to it, so the difference is visible.

Occupancy is the map rebuilt from the journal, and distances are centre-to-cell-centre,
which is the convention the rest of the paper uses.
"""
import json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
from audit_supercover_gap import CASES, replay

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/horizon_feasibility_20261120'
STEP = 0.1
RENV = {'inscribed': 0.2505, 'worst': 0.4330}


def closure(v):
    return 0.47 * v + v * v / 5.7


def horizon_of(q):
    pos = np.asarray(q['position'], float)
    tgt = np.asarray(q['target'], float)
    vel = np.asarray(q.get('velocity', [0., 0., 0.]), float)
    delta = tgt - pos
    distance = float(np.linalg.norm(delta))
    speed = max(float(np.linalg.norm(vel)), 0.5)
    braking = speed * 0.4 + speed * speed / 3.0
    horizon = min(distance, 0.6 + braking)
    return pos, pos + delta * (horizon / max(distance, 1e-9)), float(np.linalg.norm(vel))


def slack_at(station, occupied, required):
    if len(occupied) == 0:
        return float('inf')
    d = np.linalg.norm(occupied - station, axis=1).min()
    return float(d - required)


def main():
    OUT.mkdir(exist_ok=True)
    rows = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        checks, _, _, _ = replay(run)
        name = Path(rel).name
        for q, occ, _free in checks:
            if not occ:
                continue
            pos, end, speed = horizon_of(q)
            occupied = np.array(sorted(occ), float)
            length = float(np.linalg.norm(end - pos))
            n = max(2, int(np.ceil(length / STEP)) + 1)
            stations = pos + (end - pos) * (np.arange(n) / (n - 1))[:, None]
            row = dict(case=name, seq=q['sequence'], verdict=q.get('verdict'),
                       speed=round(speed, 4), horizon=round(length, 3))
            for key, renv in RENV.items():
                required = renv + closure(speed)
                station_slack = [slack_at(s, occupied, required) for s in stations]
                row[f'{key}_min_slack'] = round(min(station_slack), 4)
                row[f'{key}_end_slack'] = round(slack_at(stations[-1], occupied, required), 4)
                row[f'{key}_violations'] = sum(1 for s in station_slack if s < 0)
            rows.append(row)

    both = [r for r in rows if r['inscribed_violations'] or r['worst_violations']]
    summary = dict(
        queries=len(rows),
        by_case={},
        inscribed_violating_queries=sum(1 for r in rows if r['inscribed_violations']),
        worst_violating_queries=sum(1 for r in rows if r['worst_violations']),
        inscribed_min_slack=round(min(r['inscribed_min_slack'] for r in rows), 4),
        worst_min_slack=round(min(r['worst_min_slack'] for r in rows), 4),
        endpoint_vs_horizon=sum(1 for r in rows
                                if r['worst_end_slack'] >= 0 > r['worst_min_slack']),
    )
    for case in sorted({r['case'] for r in rows}):
        sub = [r for r in rows if r['case'] == case]
        summary['by_case'][case] = dict(
            queries=len(sub),
            inscribed_violating=sum(1 for r in sub if r['inscribed_violations']),
            worst_violating=sum(1 for r in sub if r['worst_violations']),
            worst_min_slack=round(min(r['worst_min_slack'] for r in sub), 4),
            inscribed_min_slack=round(min(r['inscribed_min_slack'] for r in sub), 4))
    (OUT / 'summary.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1),
                                      encoding='utf-8')
    print(json.dumps(summary, indent=2))
    print('\nworst offenders (r_env = 0.433):')
    for r in sorted(rows, key=lambda x: x['worst_min_slack'])[:8]:
        print(f"  {r['case']:22s} seq {r['seq']:4d} {r['verdict']:11s} v={r['speed']:.3f} "
              f"H={r['horizon']:.2f} slack {r['worst_min_slack']:+.3f} "
              f"(end {r['worst_end_slack']:+.3f}) viol {r['worst_violations']}")


if __name__ == '__main__':
    main()
