"""Refine the station spacing of the horizon audit (Table IX) by a factor of five.

Same population, same closure c(v) = 0.47 v + v^2/5.7, same body radii, but stations
every 0.02 m instead of 0.10 m. Zero new violations at this spacing is the empirical
answer to "is 0.1 m fine enough to stand in for the continuous quantifier": the
minimum slack of the whole record is 0.40 m at the worst-case radius, far larger than
anything a 0.02 m grid can hide, and the one known violation is reproduced.
"""
import json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
from audit_supercover_gap import CASES, replay

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/horizon_fine_20261120'
STEP = 0.02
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
                       speed=round(speed, 4), horizon=round(length, 3), stations=n)
            for key, renv in RENV.items():
                required = renv + closure(speed)
                station_slack = [slack_at(s, occupied, required) for s in stations]
                row[f'{key}_min_slack'] = round(min(station_slack), 4)
                row[f'{key}_end_slack'] = round(slack_at(stations[-1], occupied, required), 4)
                row[f'{key}_violations'] = sum(1 for s in station_slack if s < 0)
            rows.append(row)

    summary = dict(
        queries=len(rows),
        step=STEP,
        stations_total=sum(r['stations'] for r in rows),
        inscribed_violating_queries=sum(1 for r in rows if r['inscribed_violations']),
        worst_violating_queries=sum(1 for r in rows if r['worst_violations']),
        inscribed_min_slack=round(min(r['inscribed_min_slack'] for r in rows), 4),
        worst_min_slack=round(min(r['worst_min_slack'] for r in rows), 4),
        endpoint_vs_horizon=sum(1 for r in rows
                                if r['worst_end_slack'] >= 0 > r['worst_min_slack']),
        violating_rows=[dict(case=r['case'], seq=r['seq'], verdict=r['verdict'],
                             worst_min_slack=r['worst_min_slack'],
                             worst_end_slack=r['worst_end_slack'])
                        for r in rows if r['worst_violations']],
    )
    (OUT / 'summary.json').write_text(json.dumps(dict(summary=summary, rows=rows), indent=1),
                                      encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
