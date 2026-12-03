# -*- coding: utf-8 -*-
"""A-item diagnosis: trace the 14 unknown cells of the first guarded query.

Reconstructs the map state at the query from map_delta history, then classifies
each sampled cell geometrically against the sense camera (level, 0.35 m ahead,
+0.12 m, focal 18 mm / 320x240, near clip 0.05, depth range gate 0.7-35 m).
"""
import io, json, math, os

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
P = os.path.join(BASE, r"results\guarded_fallback_gui_20261119\visible_guarded\evidence.jsonl")
CELL = 0.75
EYE_FWD, EYE_UP = 0.35, 0.12
RANGE_MIN, RANGE_MAX = 0.7, 35.0
FOCAL = 18.0
APERTURE = 20.955           # Isaac Sim pinhole default horizontal aperture (mm)
W, H = 320, 240

hfov = 2 * math.atan(APERTURE / 2 / FOCAL)
vfov = 2 * math.atan(math.tan(hfov / 2) * H / W)
print("HFOV %.1f deg  VFOV %.1f deg  near clip 0.05 m  range gate %.1f-%.1f m"
      % (math.degrees(hfov), math.degrees(vfov), RANGE_MIN, RANGE_MAX))

records = []
with io.open(P, "r", encoding="utf-8") as fh:
    for line in fh:
        line = line.strip()
        if line:
            records.append(json.loads(line))

free, occ = set(), set()
free_first = {}
frozen = None
qidx = 0
for rec in records:
    kind = rec.get("kind")
    if kind == "map_delta":
        for c in rec.get("added_free", []):
            free.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
        for c in rec.get("added_occupied", []):
            occ.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
        for c in rec.get("removed_free", []):
            free.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
        for c in rec.get("removed_occupied", []):
            occ.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
    elif kind in ("guarded_query", "guarded_recheck"):
        qidx += 1
        if qidx == 1:
            frozen = dict(pos=np.asarray(rec["position"]),
                          tgt=np.asarray(rec["target"]),
                          cells=[tuple(np.round(np.asarray(c) / CELL) * CELL)
                                 for c in rec["sample_cells"]],
                          rec=rec,
                          free=set(free), occ=set(occ))

cells = frozen["cells"]
pos, tgt = frozen["pos"], frozen["tgt"]
free0, occ0 = frozen["free"], frozen["occ"]
print("\nquery #1 at %s, %d unique cells" % (np.round(pos, 3), len(cells)))
n_free = len(set(cells) & free0)
n_occ = len(set(cells) & occ0)
n_unk = len(set(cells) - free0 - occ0)
print("recomputed from history: free=%d occupied=%d unknown=%d (recorded %d/%d/%d)"
      % (n_free, n_occ, n_unk, frozen["rec"]["free"], frozen["rec"]["occupied"],
         frozen["rec"]["unknown"]))
assert (n_free, n_occ, n_unk) == (frozen["rec"]["free"], frozen["rec"]["occupied"],
                                  frozen["rec"]["unknown"])

heading = (tgt - pos)[:2]
heading /= np.linalg.norm(heading)
perp = np.array([-heading[1], heading[0]])
eye = pos + np.array([heading[0] * EYE_FWD, heading[1] * EYE_FWD, EYE_UP])

print("\nheading %s  eye %s" % (np.round(heading, 3), np.round(eye, 3)))
print("%-22s %-9s %5s %5s %5s  %6s %6s %6s %7s  %s"
      % ("cell", "state", "along", "lat", "dz", "range", "azim", "elev", "inFOV", "why"))

rows = []
for c in sorted(cells):
    d = np.asarray(c) - eye
    dh = d[:2]
    along = float(dh @ heading)
    lat = float(dh @ perp)
    rng = float(np.linalg.norm(d))
    horiz = float(np.linalg.norm(dh))
    elev = math.degrees(math.atan2(d[2], horiz)) if horiz > 1e-9 else 90.0 * np.sign(d[2] or 1)
    azim = math.degrees(math.atan2(lat, along)) if (abs(along) + abs(lat)) > 1e-9 else 0.0
    state = "free" if c in free0 else "occup" if c in occ0 else "unknown"
    in_fov = (along > 0 and abs(azim) <= math.degrees(hfov / 2)
              and abs(elev) <= math.degrees(vfov / 2))
    why = []
    if along <= 0:
        why.append("behind")
    if abs(azim) > math.degrees(hfov / 2):
        why.append("azim>%.0f" % math.degrees(hfov / 2))
    if abs(elev) > math.degrees(vfov / 2):
        why.append("elev>%.0f" % math.degrees(vfov / 2))
    if in_fov and rng < RANGE_MIN:
        why.append("range<%.1f" % RANGE_MIN)
    rows.append((c, state, along, lat, d[2], rng, azim, elev, in_fov, why))
    print("%-22s %-9s %5.2f %5.2f %5.2f  %6.2f %6.1f %6.1f %7s  %s"
          % (str(tuple(round(v, 2) for v in c)), state, along, lat, d[2], rng, azim,
             elev, in_fov, ",".join(why) or "-"))

# Was each unknown cell ever labelled free later in this run?
final_free = set()
with io.open(os.path.join(os.path.dirname(P), "known_free_voxels.json"), "r", encoding="utf-8") as fh:
    for c in json.load(fh):
        final_free.add(tuple(np.round(np.asarray(c) / CELL) * CELL))

print("\nunknown cells eventually labelled free anywhere in the run: %d / %d"
      % (sum(1 for r in rows if r[1] == "unknown" and r[0] in final_free),
         sum(1 for r in rows if r[1] == "unknown")))
print("distinct states: ", {s: sum(1 for r in rows if r[1] == s) for s in ("free", "occup", "unknown")})
