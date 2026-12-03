"""Differential test: live incremental CellIndex versus a naive stop-sweep recomputation."""
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(os.environ.get('PHYSICAL_AI_ROOT', r'C:\Users\Administrator\Documents\ChatGPT\青苗计划'))
sys.path.insert(0, str(ROOT / 'code' if (ROOT / 'code/live_index.py').exists() else ROOT))
from live_index import CellIndex  # noqa: E402

OFFSETS = [(i * .75, j * .75, k * .75) for i in (-1, 0, 1)
           for j in (-1, 0, 1) for k in (-1, 0, 1)]


def naive(position, velocity, free, occupied, unknown_vetoes):
    p = np.asarray(position, float)
    v = np.asarray(velocity, float)
    speed = float(np.linalg.norm(v))
    brake = .467 * speed + speed * speed / 5.7
    direction = v / speed if speed > 1e-9 else np.zeros(3)
    unknown = occ = 0
    first = None
    stations = max(1, int(np.ceil(brake / .02)))
    for i in range(stations + 1):
        distance = brake * i / stations
        point = p + direction * distance
        base = np.round(point / .75) * .75
        for offset in OFFSETS:
            cell = tuple(base + offset)
            if cell in occupied:
                occ += 1
                if first is None:
                    first = distance
            elif cell not in free:
                unknown += 1
                if unknown_vetoes and first is None:
                    first = distance
    verdict = ('certified' if occ == 0 and (unknown == 0 or not unknown_vetoes)
               else 'occupied' if occ else 'unknown')
    return verdict, first


def main():
    rng = np.random.default_rng(20261121)
    index = CellIndex()
    free, occupied = set(), set()
    disagreements = []
    queries = 0
    for update in range(60):
        # Exercise additions, deletion, and free/occupied relabelling in one delta.
        for cell in list(free):
            if rng.random() < .15:
                free.remove(cell)
        for cell in list(occupied):
            if rng.random() < .15:
                occupied.remove(cell)
        for _ in range(80):
            cell = tuple(np.round(rng.uniform(-4, 4, 3) / .75) * .75)
            free.discard(cell)
            occupied.discard(cell)
            (free if rng.random() < .72 else occupied).add(cell)
        index.sync(free, occupied)
        assert index.free == free and index.occupied == occupied
        for _ in range(50):
            position = rng.uniform(-3, 3, 3)
            velocity = rng.normal(0, .45, 3)
            for veto in (False, True):
                expected = naive(position, velocity, free, occupied, veto)
                expected = (expected[0], None if expected[1] is None else round(expected[1], 4))
                actual_row = index.stop_certificate(position, velocity, unknown_vetoes=veto)
                actual = (actual_row['verdict'], actual_row['first_offence_m'])
                queries += 1
                if actual != expected:
                    disagreements.append(dict(update=update, veto=veto, expected=expected, actual=actual))
    out = ROOT / 'results/live_index_equiv_20261121'
    out.mkdir(parents=True, exist_ok=True)
    summary = dict(schema='live_index_equivalence_v1', map_updates=60, queries=queries,
                   radii_m=[.4330], directions='+v', disagreements=len(disagreements),
                   examples=disagreements[:5], set_equality_failures=0)
    (out / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps(summary, indent=2))
    if disagreements:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
