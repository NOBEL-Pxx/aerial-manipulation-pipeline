"""When the body-aware rule withdraws a permit, can the vehicle still stop safely?

The 37 withdrawn permits are a statement about evidence, not about physics.  The
question that decides whether the refusal is *actionable* is asked at the instant
of refusal: from the recorded state, along the recorded velocity, over the fitted
brake c(v) = 0.47 v + v^2/5.7, is the stop sweep (body + tracking tube radius)
inside known-free space, or does it reach unknown, or does it already touch
occupied?  The third answer is the one the paper's title is about: a certificate
that arrives after the stopping distance has been eaten cannot be discharged at all.

Read-only, cell resolution, gate lattice.  Output: results/refusal_stop_20261120/summary.json
"""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import CASES, replay, tube, key      # noqa: E402
from audit_contract_envelope import horizon_of, closure, RENV  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / 'results/refusal_stop_20261120'
EPS = {'zero': 0.0, 'terminal': 0.015, 'dynamic': 0.208, 'wide': 0.400, 'inclusive': 1.200}


def classify(pos, dhat, speed, occ, free, rc):
    stop_end = pos + dhat * closure(speed)
    sweep = tube(pos, stop_end, rc)
    if sweep & occ:
        return 'stop_touches_occupied'
    if not sweep <= free:
        return 'stop_reaches_unknown'
    return 'stop_certified'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    out = {}
    for name_eps, eps in EPS.items():
        rc = RENV + eps
        stats = {'kept': {'stop_certified': 0, 'stop_reaches_unknown': 0, 'stop_touches_occupied': 0},
                 'withdrawn': {'stop_certified': 0, 'stop_reaches_unknown': 0, 'stop_touches_occupied': 0},
                 'withdrawn_rows': [], 'blocked_rows': []}
        for rel in CASES:
            run = Path(__file__).resolve().parent.parent / rel
            if not (run / 'evidence.jsonl').exists():
                continue
            checks, _o, _f, _c = replay(run)
            for q, occ, free in checks:
                if not occ:
                    continue
                pos, end, speed, dhat = horizon_of(q)
                verdict = (q.get('verdict') or '').lower()
                cover = tube(pos, end, rc)
                gap_cells = cover - occ - free
                cls = classify(pos, dhat, speed, occ, free, rc)
                if verdict != 'clear':
                    stats['blocked_rows'].append(dict(case=Path(rel).name, seq=q['sequence'],
                                                      verdict=verdict, stop=cls))
                    continue
                bucket = 'withdrawn' if gap_cells else 'kept'
                stats[bucket][cls] += 1
                if bucket == 'withdrawn':
                    stats['withdrawn_rows'].append(dict(case=Path(rel).name, seq=q['sequence'],
                                                        missing=len(gap_cells),
                                                        speed=round(speed, 3),
                                                        brake=round(closure(speed), 3), stop=cls,
                                                        horizon=round(float(q['horizon_m']), 3)))
        out[name_eps] = stats
        print(name_eps, 'kept', stats['kept'], '| withdrawn', stats['withdrawn'])
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1))
    print('written', OUT / 'summary.json')


if __name__ == '__main__':
    main()
