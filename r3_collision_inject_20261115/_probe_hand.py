import json, sys
from pathlib import Path
import numpy as np

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
from audit_supercover_gap import replay, tube                     # noqa: E402
from audit_exec_region import CASES, positions_of                  # noqa: E402
from audit_monitor_lead import frames_of, in_force                 # noqa: E402

rel = CASES[0]
run = ROOT / rel
checks, _o, _f, _c = replay(run)
pos, sp, dh = frames_of(run, len(positions_of(run)))
tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
             for q, occ, free in checks], key=lambda x: x[0])
fidx = in_force(tl, len(pos))
RENV, DT = 0.4330, 1/60

# acceleration distribution
v = sp[:, None] * dh
a = np.linalg.norm(np.diff(v, axis=0), axis=1) / DT
print("a p50/p95/p99/max", np.round(np.percentile(a, [50, 95, 99, 100]), 3),
      "at frame", int(np.argmax(a)), "speed there", round(float(sp[np.argmax(a)]), 3))
for q in [50, 95, 99]:
    aa = float(np.percentile(a, q))
    print(f"  a_p{q} = {aa:.3f} -> e_int {aa*DT*DT/8*1000:.4f} mm")

# switch intervals that fail at eps=0
bad = []
for i in range(len(pos) - 1):
    j = fidx[i]
    if j < 0 or fidx[i + 1] == j:
        continue
    c = tube(pos[i], pos[i + 1], RENV)
    if not c <= tl[j][3]:
        bad.append((i, j, int(fidx[i + 1])))
print("failing switch intervals (eps=0):", bad)
for i, j, nj in bad:
    c = tube(pos[i], pos[i + 1], RENV)
    free_j, free_n = tl[j][3], tl[nj][3]
    print(" frame", i, "->", i + 1, "cert", j, "->", nj,
          "seg gemm", len(c), "cells outside old:", len(c - free_j),
          "outside new:", len(c - free_n),
          "pos", np.round(pos[i], 3), np.round(pos[i + 1], 3),
          "speed", round(float(sp[i]), 3))
    print("   cells outside old:", sorted(c - free_j)[:8])
    print("   cert j issued at sample", tl[j][0], "cert n at", tl[nj][0])

# does the same interval fail with e_int?
for q in [95, 99, 100]:
    aa = float(np.percentile(a, q))
    e = aa*DT*DT/8
    n0 = n2 = 0
    for i in range(len(pos) - 1):
        j = fidx[i]
        if j < 0:
            continue
        if not tube(pos[i], pos[i + 1], RENV) <= tl[j][3]:
            n0 += 1
        if not tube(pos[i], pos[i + 1], RENV + e) <= tl[j][3]:
            n2 += 1
    print(f"a_p{q}: e_int {e*1000:.4f} mm -> eps0 fails {n0}, with e_int {n2}")
