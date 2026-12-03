"""Frame-level audit: is the *executed* body inside the certificate that was in force?

The query-level audit (audit_contract_envelope.py) checks the tube the gate was
asked about. This one asks the question the contract actually needs: at every
recorded frame, take the body ball of radius r_env + eps about the measured
position and test it against the map state the gate had at the last permit
issued before that frame.  It is the frame-level form of

    ExecutedRegion(t)  subset of  CertifiedRegion(t)

with the certificate taken to stay in force until the next query supersedes it.
Read-only; rebuilds map state by replaying map_delta events as in
audit_supercover_gap.py (same lattice, same gate semantics).
"""
import json
from pathlib import Path
import numpy as np

from audit_supercover_gap import ROOT, CELL, key, replay  # noqa: F401

RENV = 0.4330
EPS = {'zero': 0.0, 'terminal': 0.015, 'dynamic': 0.208, 'wide': 0.400, 'inclusive': 1.200}
OUT = ROOT / 'results/exec_region_20261120'
CASES = [
    'results/guarded_fallback_gui_v2_20261119/unseen_guarded',
    'results/guarded_fallback_gui_v2_20261119/visible_guarded',
    'results/guarded_fallback_gui_v2_20261119/late12_guarded',
    'results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate',
    'results/second_gate_v4_20261120/unseen_v4_cell',
]


def positions_of(run):
    """Frame-indexed measured positions: global_frames.jsonl if present, else flight.npy."""
    fj = run / 'global_frames.jsonl'
    if fj.exists():
        fr = [json.loads(x) for x in fj.read_text(encoding='utf-8').splitlines()]
        return np.asarray([f['position'] for f in fr], float)
    return np.load(run / 'flight.npy').astype(float)


def ball_cells(p, r):
    """Cells whose centre lies within r of p (voxelised ball about the measured body)."""
    lo = np.floor((np.asarray(p, float) - r) / CELL - .5).astype(int)
    hi = np.ceil((np.asarray(p, float) + r) / CELL + .5).astype(int)
    g = np.stack(np.meshgrid(np.arange(lo[0], hi[0] + 1), np.arange(lo[1], hi[1] + 1),
                             np.arange(lo[2], hi[2] + 1), indexing='ij'), -1).reshape(-1, 3)
    pts = g.astype(float) * CELL
    return {key(pts[i]) for i in np.flatnonzero(np.linalg.norm(pts - p, axis=1) <= r)}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = []
    for rel in CASES:
        run = ROOT / rel
        if not (run / 'evidence.jsonl').exists():
            print('SKIP', rel); continue
        checks, _o, _f, _c = replay(run)
        pos = positions_of(run)
        n = len(pos)
        # certificate timeline: (sample, verdict, occ, free)
        tl = [(int(q['sample']), (q.get('verdict') or '').lower(), occ, free) for q, occ, free in checks]
        tl.sort(key=lambda x: x[0])
        row = dict(case=rel, frames=n, permits=len(tl))
        per = {}
        for name, eps in EPS.items():
            r = RENV + eps
            n_valid = n_viol_free = n_viol_occ = 0
            viol_seq = set()
            j = -1
            for i in range(n):
                while j + 1 < len(tl) and tl[j + 1][0] <= i:
                    j += 1
                if j < 0 or tl[j][1] == 'blocked':
                    continue                      # nothing certified in force
                n_valid += 1
                cells = ball_cells(pos[i], r)
                occ, free = tl[j][2], tl[j][3]
                if cells & occ:
                    n_viol_occ += 1
                    viol_seq.add(tl[j][0])
                elif not cells <= free:
                    n_viol_free += 1
                    viol_seq.add(tl[j][0])
            per[name] = dict(frames_with_certificate=n_valid, ball_hits_occupied=n_viol_occ,
                             ball_leaves_known_free=n_viol_free,
                             violating_certificates=len(viol_seq))
        row['eps'] = per
        report.append(row)
        print(rel, json.dumps(per))
    (OUT / 'summary.json').write_text(json.dumps(report, indent=1))
    print('written', OUT / 'summary.json')


if __name__ == '__main__':
    main()
