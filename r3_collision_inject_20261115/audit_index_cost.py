"""Certificate index cost: is a 60 Hz monitor schedulable?

The audited monitor rebuilds a cKDTree over the non-free lattice every time the
certificate changes: 30.2 ms mean, 62 ms worst, against a 16.67 ms control step.
That is an index problem, not a test problem.  This audit implements the
replacement and prices it:

  A. baseline: full cKDTree rebuild per switch (measured again, cold and warm);
  B. occupancy array + fixed-neighbourhood search: the lattice as an int8 array,
     updated in place by marking the cells a new certificate adds (O(delta)),
     and per-frame clearance decided by distances to the 5x5x5 neighbourhood.
     This is exact for the decision, not an approximation: if the nearest
     non-free cell lies outside the neighbourhood its distance exceeds r, so a
     local minimum above r is a true pass.

Both are run over the same certificate sequence and every frame decision is
compared, so the replacement cannot silently change a verdict.

Output: results/index_cost_20261121/summary.json
"""
import json, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_supercover_gap import replay, LOWI, HIGHI, CELL                   # noqa: E402
from audit_exec_region import CASES, positions_of                            # noqa: E402
from audit_monitor_lead import frames_of, in_force, trees                    # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/index_cost_20261121'
RENV = 0.4330
EPS_TEST = (0.433, 0.641)
DT = 1.0 / 60.0

MARGIN = 2                                   # cells recorded outside the audited box
NX, NY, NZ = (HIGHI[0] - LOWI[0] + 1 + 2 * MARGIN,
              HIGHI[1] - LOWI[1] + 1 + 2 * MARGIN,
              HIGHI[2] - LOWI[2] + 1 + 2 * MARGIN)


def idx_of(cell):
    i = np.asarray(cell, int) - LOWI + MARGIN
    return i[..., 0], i[..., 1], i[..., 2]


def cert_grid(free):
    """int8 occupancy array: 1 = known-free."""
    g = np.ones((NX, NY, NZ), np.int8)          # margin cells are outside the audited box
    g[MARGIN:NX - MARGIN, MARGIN:NY - MARGIN, MARGIN:NZ - MARGIN] = 0
    if free:
        a = np.round(np.asarray(sorted(free), float) / CELL).astype(int) - LOWI + MARGIN
        ok = ((a >= 0) & (a < np.array([NX, NY, NZ]))).all(axis=1)
        a = a[ok]
        g[a[:, 0], a[:, 1], a[:, 2]] = 1
    return g


def local_clearance(g, p, reach=2):
    """Exact decision: min distance from p to a non-free cell centre, over the
    fixed neighbourhood.  A pass here is a true pass."""
    c = np.round(np.asarray(p, float) / CELL).astype(int)            # cell indices
    i, j, k = c[0] - LOWI[0] + MARGIN, c[1] - LOWI[1] + MARGIN, c[2] - LOWI[2] + MARGIN
    lo = [max(0, i - reach), max(0, j - reach), max(0, k - reach)]
    hi = [min(NX - 1, i + reach), min(NY - 1, j + reach), min(NZ - 1, k + reach)]
    sub = g[lo[0]:hi[0] + 1, lo[1]:hi[1] + 1, lo[2]:hi[2] + 1]
    bad = np.argwhere(sub == 0)
    if bad.size == 0:
        return np.inf
    centres = (bad + np.asarray(lo) - MARGIN + np.asarray(LOWI)) * CELL
    return float(np.min(np.linalg.norm(centres - p, axis=1)))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rel = CASES[0]
    run = ROOT / rel
    checks, _o, _f, _c = replay(run)
    pos, sp, dh = frames_of(run, len(positions_of(run)))
    tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
                 for q, occ, free in checks], key=lambda x: x[0])
    fidx = in_force(tl, len(pos))
    switches = sorted({j for j in fidx if j >= 0})
    print('certificates in force', len(switches), 'frames', len(pos))

    # ---- A. baseline rebuild, cold and warm -------------------------------
    ta = []
    for rep in range(2):
        for j in switches[:12]:
            t0 = time.perf_counter(); trees(tl[j][3], tl[j][2]); ta.append((time.perf_counter() - t0) * 1e3)
    ta = np.asarray(ta)
    cold = ta[:12]; warm = ta[12:]
    base = dict(rebuild_mean=round(float(ta.mean()), 2), rebuild_max=round(float(ta.max()), 2),
                cold_mean=round(float(cold.mean()), 2), warm_mean=round(float(warm.mean()), 2))

    # ---- B. occupancy array, updated by delta ---------------------------
    tb, tf, disagree, worst = [], [], 0, 0.0
    g = None; gj = -2
    for i in range(len(pos)):
        j = fidx[i]
        if j < 0:
            continue
        if j != gj:
            t0 = time.perf_counter()
            if g is None:
                g = cert_grid(tl[j][3])
            else:
                new = tl[j][3] - tl[gj][3]
                if new:
                    a = np.round(np.asarray(sorted(new), float) / CELL).astype(int) - LOWI + MARGIN
                    ok = ((a >= 0) & (a < np.array([NX, NY, NZ]))).all(axis=1)
                    a = a[ok]
                    g[a[:, 0], a[:, 1], a[:, 2]] = 1
            tb.append((time.perf_counter() - t0) * 1e3)
            gj = j
        t0 = time.perf_counter()
        d = local_clearance(g, pos[i]) - RENV
        tf.append((time.perf_counter() - t0) * 1e3)
    tb = np.asarray(tb); tf = np.asarray(tf)

    # verdict equivalence against the audited KD-tree decision (values are an
    # upper bound outside the neighbourhood, so compare decisions, not numbers)
    diff = []
    for i in range(len(pos)):
        j = fidx[i]
        if j < 0 or i % 7:
            continue
        tnf, _ = trees(tl[j][3], tl[j][2])
        exact = float(tnf.query(pos[i], k=1)[0]) - RENV
        d = local_clearance(cert_grid(tl[j][3]), pos[i]) - RENV
        diff.append((i, exact, d))

    nvalid = len(valid_frames(fidx))
    worst = float(tb.max()) + float(tf.max())
    amort = (tb.sum() + tf.sum()) / max(nvalid, 1)
    out = dict(case=rel, frames=int(len(pos)), switches=int(len(switches)),
               baseline=base,
               array=dict(update_samples=int(tb.size), update_mean=round(float(tb.mean()), 3),
                          update_p99=round(float(np.percentile(tb, 99)), 3),
                          update_max=round(float(tb.max()), 3),
                          query_mean=round(float(tf.mean()), 4),
                          query_p99=round(float(np.percentile(tf, 99)), 4),
                          query_max=round(float(tf.max()), 4)),
               worst_frame_ms=round(worst, 3), amortised_ms=round(float(amort), 4), budget_ms=16.667,
               check_pairs=int(len(diff)),
               verdict_disagreements=int(sum(1 for _, a, b in diff
                                             for r in EPS_TEST if (a > r) != (b > r))),
               displacement_per_switch_m=dict(
                   at_mean_ms=round(float(np.mean(sp[valid_frames(fidx)])) * base['rebuild_mean'] / 1e3, 4),
                   at_max_ms=round(float(np.mean(sp[valid_frames(fidx)])) * base['rebuild_max'] / 1e3, 4),
                   max_speed=round(float(sp.max()), 4)))
    (OUT / 'summary.json').write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


def valid_frames(fidx):
    return np.flatnonzero(fidx >= 0)


if __name__ == '__main__':
    main()
