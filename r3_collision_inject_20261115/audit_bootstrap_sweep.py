"""Reconstruct the strict-bootstrap maps and query them at several target speeds.

Round 29 reported one target speed (0.5 m/s). This script replays each of the
four bootstrap map snapshots exactly by sequence number, then asks the same
strict stop query at 0, 0.05, 0.1, 0.25, 0.5, 0.75 and 1.0 m/s along the
task direction. It reports free/unknown/occupied query cells and the unique
unknown cells, so the failure can be attributed to the map rather than to one
speed choice.
"""
import json
from pathlib import Path
import numpy as np
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from live_index import CellIndex
from audit_fallback_containment import map_at

RUN = ROOT / 'results' / 'r29_20261121' / 'strict_bootstrap_safe_scan'
OUT = ROOT / 'results' / 'bootstrap_sweep_r30'
SPEEDS = [0.0, 0.05, 0.1, 0.25, 0.5, 0.75, 1.0]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    events = [json.loads(x) for x in (RUN / 'evidence.jsonl').read_text().splitlines()]
    goal = np.asarray(json.loads((RUN / 'summary.json').read_text())['goal'], float)
    boots = [e for e in events if e.get('kind') == 'strict_bootstrap']
    rows = []
    for e in boots:
        seq = int(e['sequence'])
        pos = np.asarray(e['position'], float)
        free, occupied = map_at(events, seq)
        idx = CellIndex()
        idx.sync(free, occupied)
        direction = goal[:2] - pos[:2]
        direction /= max(np.linalg.norm(direction), 1e-12)
        by_speed = {}
        for speed in SPEEDS:
            velocity = np.r_[speed * direction, 0.]
            q = idx.stop_certificate(pos, velocity, lookahead=.4, unknown_vetoes=True)
            by_speed[f'{speed:.2f}'] = dict(
                verdict=q['verdict'], brake_m=q['brake_m'], stations=q['stations'],
                checked_cells=q['cells'], free_cells=q['free_cells'],
                unknown_cells=q['unknown_cells'], occupied_cells=q['occupied_cells'],
                first_offence_m=q['first_offence_m'])
        rows.append(dict(round=int(e['round']), sample=int(e['sample']), sequence=seq,
                         position=[round(float(v), 6) for v in pos],
                         map_free_cells=len(free), map_occupied_cells=len(occupied),
                         queries=by_speed))
    result = dict(
        schema='strict_bootstrap_speed_sweep_v1',
        protocol=('fixed takeoff anchor; four rounds of eight optical headings; '
                  'same 3x3x3 cell stop query as the flight gate; lookahead 0.4 s; '
                  'unknown vetoes; direction is the task direction'),
        limitation=('this replays one flown bootstrap protocol; it does not enumerate '
                    'all sensing poses, speeds or safe-initialization policies'),
        speeds_m_s=SPEEDS, rounds=rows)
    (OUT / 'summary.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    for speed in SPEEDS:
        vals = [r['queries'][f'{speed:.2f}'] for r in rows]
        print(speed,
              'verdicts', [v['verdict'] for v in vals],
              'free', [v['free_cells'] for v in vals],
              'unknown', [v['unknown_cells'] for v in vals],
              'occupied', [v['occupied_cells'] for v in vals])
    print(json.dumps({'out': str(OUT / 'summary.json')}))


if __name__ == '__main__':
    main()
