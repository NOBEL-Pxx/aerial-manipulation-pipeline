"""Freeze eleven representative disagreement maps at their query state (r38).

The 803 strict-geometry disagreements were computed from historical map-delta
reconstruction.  This script extracts eleven of those states from all five source
cases and writes a self-contained frozen snapshot per state: query pose,
velocity, and the two label sets as they stood immediately before the query.
The companion audit will reload only these files and re-run both predicates.
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
PAPER = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(PAPER))

from audit_supercover_gap import CASES, replay  # noqa: E402

OUT = ROOT / 'results/frozen_geometry_r38'
SELECT = [
    ('unseen_guarded', 13),
    ('unseen_guarded', 483),
    ('unseen_guarded', 909),
    ('visible_guarded', 13),
    ('visible_guarded', 61),
    ('visible_guarded', 101),
    ('unseen_guarded_ablate', 13),
    ('unseen_guarded_ablate', 129),
    ('unseen_guarded_ablate', 245),
    ('v0.35_d1.00', 181),
    ('v0.35_d0.70', 181),
]


def main():
    wanted = set(SELECT)
    found = {}
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            continue
        name = Path(rel).name
        if not any(c == name for c, _ in wanted):
            continue
        checks, _, _, _ = replay(run)
        for q, occ, free in checks:
            key = (name, int(q['sequence']))
            if key not in wanted:
                continue
            found[key] = (q, set(free) - set(occ), set(occ))
        print(f'{name}: {len(checks)} checks')

    missing = sorted(wanted - set(found))
    if missing:
        raise SystemExit(f'missing selected states: {missing}')

    OUT.mkdir(parents=True, exist_ok=True)
    manifest = []
    for case, seq in SELECT:
        q, free, occ = found[(case, seq)]
        snap = dict(
            schema='frozen_gate_state_v1',
            case=case,
            seq=seq,
            position=[float(x) for x in q['position']],
            velocity=[float(x) for x in q['velocity']],
            source_verdict=q.get('verdict'),
            free=sorted([list(map(float, k)) for k in free]),
            occupied=sorted([list(map(float, k)) for k in occ]),
        )
        path = OUT / f'{case}__seq{seq:04d}.json'
        text = json.dumps(snap, separators=(',', ':'), sort_keys=True)
        path.write_text(text, encoding='utf-8')
        sha = hashlib.sha256(text.encode('utf-8')).hexdigest()
        manifest.append(dict(case=case, seq=seq, file=path.name, sha256=sha,
                             bytes=len(text.encode('utf-8')),
                             free_cells=len(free), occupied_cells=len(occ),
                             position=snap['position'],
                             velocity=snap['velocity']))
    meta = dict(schema='frozen_geometry_manifest_v1', selected=len(manifest),
                selection=SELECT, rows=manifest)
    (OUT / 'manifest.json').write_text(json.dumps(meta, indent=1), encoding='utf-8')
    print(json.dumps(meta, indent=2))


if __name__ == '__main__':
    main()

