"""Per-query latency of the two guarded rules, replayed on the logged queries.

The gate runs at a 0.4 s cadence; a rule that is more complete but cannot answer
inside that budget is not a runtime check. This measures the cost of both rules
on the same 1,084 logged queries and the same map state each query saw.
"""
import json, statistics, sys, time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import audit_supercover_gap as A          # noqa: E402
sys.path.insert(0, str(A.ROOT))
import guarded_inspection_v2 as V2       # noqa: E402
import guarded_inspection_v3 as V3       # noqa: E402

ROOT = A.ROOT
KEYS = ("rule", "verdict", "corridor_cells", "unknown_cells")


def timed(fn, kwargs, reps=1):
    t0 = time.perf_counter()
    out = None
    for _ in range(reps):
        out = fn(**kwargs)
    return (time.perf_counter() - t0) / reps, out


def main():
    rows = []
    total = 0
    for case in A.CASES:
        run = ROOT / case
        if not run.exists():
            print("missing", case)
            continue
        checks, _, _, _ = A.replay(run)
        print(case, len(checks), "queries")
        for q, occ, free in checks:
            pos = q["position"]
            vel = q.get("velocity", [0., 0., 0.])
            tgt = q["target"]
            kw = dict(position=pos, target=tgt, velocity=vel, occupied=occ, free=free)
            t2, o2 = timed(V2.guarded_motion_evidence, kw)
            t3, o3 = timed(V3.guarded_motion_evidence, kw)
            rows.append(dict(case=case, segment=q.get("segment"),
                             t_v2_ms=t2 * 1e3, t_v3_ms=t3 * 1e3,
                             v2=o2.get("verdict"), v3=o3.get("verdict"),
                             corridor_v3=o3.get("corridor_cells") or o3.get("total")))
            total += 1

    for name, key in (("v2 sampled", "t_v2_ms"), ("v3 traversal", "t_v3_ms")):
        vals = sorted(r[key] for r in rows)
        n = len(vals)
        print(f"{name}: n={n} mean={statistics.mean(vals):.2f} ms "
              f"p50={vals[n//2]:.2f} p95={vals[int(.95*n)]:.2f} max={vals[-1]:.2f}")

    swapped = sum(1 for r in rows if r["v2"] != r["v3"])
    print("verdicts differing between rules:", swapped, "of", total)
    with open(HERE / "results_gate_latency.json", "w", encoding="utf-8") as f:
        json.dump(dict(queries=total, rows=rows), f, indent=1)
    print("wrote results_gate_latency.json")


if __name__ == "__main__":
    main()
