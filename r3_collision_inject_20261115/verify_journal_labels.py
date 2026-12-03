"""Recompute every gate decision from its own journal row, without the map.

The earlier audit rebuilt occupancy from map deltas and could not reproduce three
verdicts, because the labels a decision saw were never written down. The re-flown
run logs them: sample_cells (the envelope read), occupied_cells and free_cells (the
labels those cells carried) and corridor_cells (the tier-1 subset). This script
recomputes the verdict from that row alone and compares with what the gate recorded,
then re-runs the deployed rule on the map rebuilt from deltas, for contrast.

Cell conventions differ between the two paths: the row's label lists are cell centres
in metres, the replay's sets are lattice indices, and the rule functions expect the
latter. Both comparisons stay inside one convention.
"""
import json, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
import guarded_inspection_v2 as g2
from audit_supercover_gap import replay

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
RUN = ROOT / 'results/journal_snapshot_20261120/unseen_snapshot'
BASE = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
OUT = ROOT / 'results/journal_snapshot_20261120'


def rows(run):
    out = []
    for line in (run / 'evidence.jsonl').read_text(encoding='utf-8', errors='replace').splitlines():
        try:
            r = json.loads(line)
        except Exception:
            continue
        if r.get('kind') == 'guarded_query':
            out.append(r)
    return out


def verdict_of(r):
    occupied = {tuple(c) for c in r['occupied_cells']}
    free = {tuple(c) for c in r['free_cells']}
    corridor = {tuple(c) for c in r['corridor_cells']}
    if occupied:
        return 'blocked'
    if corridor - free - occupied:
        return 'undecidable'
    return 'clear'


def main():
    snap = rows(RUN)
    labelled = sum(1 for r in snap if 'occupied_cells' in r and 'corridor_cells' in r)
    bad = [(r['sequence'], r['verdict'], verdict_of(r)) for r in snap
           if verdict_of(r) != r['verdict']]

    checks, _, _, _ = replay(RUN)
    delta = []
    for q, occ, free in checks:
        v = g2.guarded_motion_evidence(q['position'], q['target'],
                                      q.get('velocity', [0., 0., 0.]), occ, free)['verdict']
        if v != q['verdict']:
            delta.append((q['sequence'], q['verdict'], v))

    base = rows(BASE)
    same = (len(base) == len(snap)
            and all(a['sequence'] == b['sequence'] and a['verdict'] == b['verdict']
                    and a['sample'] == b['sample'] for a, b in zip(base, snap)))

    summary = dict(queries=len(snap), rows_with_labels=labelled,
                   verdict_from_labels=len(snap) - len(bad),
                   label_disagreements=len(bad), label_detail=bad[:5],
                   verdict_from_map_deltas=len(checks) - len(delta),
                   map_delta_disagreements=len(delta), map_delta_detail=delta[:5],
                   same_verdict_sequence_as_replicate=bool(same),
                   envelope_cells_mean=round(sum(r['total'] for r in snap) / len(snap), 1))
    (OUT / 'verify_labels.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
