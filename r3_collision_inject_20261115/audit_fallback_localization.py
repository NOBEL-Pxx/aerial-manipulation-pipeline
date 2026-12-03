"""Localize the persistent uncovered cells in executed fallback audits.

The round-29 audit counts intervals that contain at least one cell outside the
refusal-time known-free map. This script asks whether those intervals are many
independent gaps or repeated observations of a small persistent boundary gap.
It reports the union and intersection of uncovered cells, their spatial
distance to the anchor and executed path, and whether they touch known-occupied
cells. It does not reinterpret contact-free motion as a collision.
"""
import json
from pathlib import Path
import numpy as np
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import tube
from audit_handover import RENV, EPS
from audit_fallback_containment import map_at

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / 'results' / 'closed_loop_20261121'
OUT = ROOT / 'results' / 'fallback_localization_r30'
CELL = 0.75
NAMES = ['visible_containment_la04_w15', 'visible_occupied_la04_w15',
         'visible_occupied_la00_w15', 'visible_check_la04_w15']


def center(cell):
    return np.asarray(cell, float)


def neighbour_occupied(cell, occupied):
    # 26-neighbourhood includes face, edge and corner contact.
    x, y, z = cell
    for dx in (-CELL, 0, CELL):
        for dy in (-CELL, 0, CELL):
            for dz in (-CELL, 0, CELL):
                if (dx or dy or dz) and (round(x + dx, 6), round(y + dy, 6), round(z + dz, 6)) in occupied:
                    return True
    return False


def localize(name):
    run = RUNS / name
    events = [json.loads(x) for x in (run / 'evidence.jsonl').read_text().splitlines()]
    anchor_event = next(e for e in events if e.get('kind') == 'fixed_stop_anchor')
    sample = int(anchor_event['sample'])
    seq = int(anchor_event['sequence'])
    flight = np.load(run / 'flight.npy')
    free, occupied = map_at(events, seq)
    post = flight[sample:]
    anchor = post[0]

    per_radius = {}
    for label, radius in [('eps0', RENV), ('eps208', RENV + EPS)]:
        intervals = 0
        union = set()
        intersection = None
        first = {}
        last = {}
        counts = []
        for i in range(sample, len(flight) - 1):
            outside = tube(flight[i], flight[i + 1], radius) - free
            intervals += 1
            if not outside:
                continue
            union |= outside
            intersection = set(outside) if intersection is None else intersection & outside
            counts.append(len(outside))
            for cell in outside:
                first.setdefault(cell, i)
                last[cell] = i
        intersection = intersection or set()

        cells = []
        for cell in sorted(union):
            p = center(cell)
            dist_path = float(np.linalg.norm(post - p[None, :], axis=1).min())
            cells.append(dict(
                cell=[round(float(v), 4) for v in cell],
                center_m=[round(float(v), 4) for v in p],
                first_interval=int(first[cell]),
                last_interval=int(last[cell]),
                observed_intervals=int(last[cell] - first[cell] + 1),
                distance_to_anchor_m=round(float(np.linalg.norm(p - anchor)), 4),
                distance_to_executed_path_m=round(dist_path, 4),
                adjacent_to_known_occupied=neighbour_occupied(cell, occupied)))
        per_radius[label] = dict(
            intervals=intervals,
            intervals_with_outside=len(counts),
            unique_outside_cells=len(union),
            persistent_all_outside_intervals=len(intersection),
            max_outside_cells_per_interval=max(counts) if counts else 0,
            max_outside_cells_cell_ids=[[round(float(v), 4) for v in c] for c in sorted(intersection)],
            union_cells=cells)

    return dict(case=name, refusal_sample=sample, post_refusal_samples=len(post),
                map_free_cells=len(free), map_occupied_cells=len(occupied),
                anchor_m=[round(float(v), 4) for v in anchor],
                eps0=per_radius['eps0'], eps208=per_radius['eps208'])


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = [localize(n) for n in NAMES if (RUNS / n / 'evidence.jsonl').exists()]
    result = dict(
        schema='fallback_localization_v1',
        interpretation=('A failure interval is counted once per executed capsule. '
                        'The union/intersection fields distinguish repeated observations '
                        'of a persistent uncovered boundary from independent gaps. '
                        'No entry in this file demonstrates a physical collision.'),
        runs=rows)
    (OUT / 'summary.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    brief = [{k: r[k] for k in ('case', 'refusal_sample')} | {
        'eps0': {k: r['eps0'][k] for k in
                 ('intervals', 'intervals_with_outside', 'unique_outside_cells',
                  'persistent_all_outside_intervals', 'max_outside_cells_per_interval')},
        'eps208': {k: r['eps208'][k] for k in
                   ('intervals', 'intervals_with_outside', 'unique_outside_cells',
                    'persistent_all_outside_intervals', 'max_outside_cells_per_interval')}}
        for r in rows]
    print(json.dumps(brief, indent=1))


if __name__ == '__main__':
    main()
