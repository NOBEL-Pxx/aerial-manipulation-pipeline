import sys
from pathlib import Path
import numpy as np

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
sys.path.insert(0, str(ROOT / 'r3_collision_inject_20261115'))
from audit_supercover_gap import replay, tube
from audit_exec_region import ball_cells        # noqa: E402
from audit_exec_region import CASES, positions_of               # noqa: E402
from audit_monitor_lead import frames_of, in_force              # noqa: E402

rel = CASES[0]
run = ROOT / rel
checks, _o, _f, _c = replay(run)
pos, sp, dh = frames_of(run, len(positions_of(run)))
tl = sorted([(int(q['sample']), (q.get('verdict') or '').lower(), occ, free)
             for q, occ, free in checks], key=lambda x: x[0])
fidx = in_force(tl, len(pos))
RENV, DT = 0.4330, 1/60
CELL = (8.25, -24.0, 8.25)

for i in (3880, 3881, 3882):
    j = fidx[i]
    print("frame", i, "cert", j, "speed", round(float(sp[i]), 4),
          "pos", np.round(pos[i], 4))
    for jj in (148, 149):
        print("   cert", jj, "sample", tl[jj][0], "cell free in it:", CELL in tl[jj][3],
              "| dist to centre", round(float(np.linalg.norm(np.asarray(pos[i]) - np.asarray(CELL))), 5))
    print("   ball_cells at frame:", CELL in ball_cells(pos[i], RENV),
          "| tube degenerate:", CELL in tube(pos[i], pos[i], RENV))

seg = tube(pos[3881], pos[3882], RENV)
print("segment cells", len(seg), "cell in seg:", CELL in seg)
print("seg len mm", float(np.linalg.norm(pos[3882] - pos[3881])) * 1000)

# which frames fail the frame-level containment at eps=0 (for cross-check)
bad_f = [i for i in range(len(pos)) if fidx[i] >= 0 and not ball_cells(pos[i], RENV) <= tl[fidx[i]][3]]
print("frame-level eps0 failures:", bad_f[:10], "count", len(bad_f))

a = np.linalg.norm(np.diff(sp[:, None] * dh, axis=0), axis=1) / DT
e = float(a.max()) * DT * DT / 8
bad_s = []
for i in range(len(pos) - 1):
    j = fidx[i]
    if j >= 0 and not tube(pos[i], pos[i + 1], RENV + e) <= tl[j][3]:
        bad_s.append((i, int(fidx[i + 1])))
print("eps0 + e_int failures:", bad_s)
