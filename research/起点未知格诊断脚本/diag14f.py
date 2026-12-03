# -*- coding: utf-8 -*-
"""A-item part 6: coverability of the 14 unknown cells by the sensing poses the code actually uses."""
import io, json, math, os

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
P = os.path.join(BASE, r"results\guarded_fallback_gui_20261119\visible_guarded\evidence.jsonl")
CELL = 0.75
HFOV, VFOV = math.radians(60.4), math.radians(47.2)
EYE_FWD, EYE_UP = 0.35, 0.12

recs = []
with io.open(P, "r", encoding="utf-8") as fh:
    for line in fh:
        if line.strip():
            recs.append(json.loads(line))

q = next(r for r in recs if r.get("kind") == "guarded_query")
pos = np.asarray(q["position"])
tgt = np.asarray(q["target"])
h0 = (tgt - pos)[:2]
h0 /= np.linalg.norm(h0)


def rot(h, deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]) @ np.asarray(h)


def frustum_ok(cell, hdg, pitch):
    h = rot(h0, hdg)
    eye = pos + np.array([h[0] * EYE_FWD, h[1] * EYE_FWD, EYE_UP])
    d = np.asarray(cell) - eye
    p = math.radians(pitch)
    fwd = np.array([h[0] * math.cos(p), h[1] * math.cos(p), math.sin(p)])
    right = np.array([h[1], -h[0], 0.])
    up = np.cross(right, fwd)
    f = float(d @ fwd)
    if f <= 0:
        return False
    return (abs(math.atan2(float(d @ right), f)) <= HFOV / 2
            and abs(math.atan2(float(d @ up), f)) <= VFOV / 2)


poses = [("fwd", 0, 0), ("L60", 60, 0), ("R60", -60, 0), ("L120", 120, 0),
         ("R120", -120, 0), ("back+lvl", 180, 0), ("fwd-down40", 0, -40),
         ("back-down40", 180, -40)]

free0 = set()
for r in recs:
    if r.get("kind") == "guarded_query":
        break
    if r.get("kind") == "map_delta":
        for c in r.get("added_free", []):
            free0.add(tuple(np.round(np.asarray(c) / CELL) * CELL))

print("first query: %d cells" % len(q["sample_cells"]))
print("%-24s %-9s %s" % ("cell", "state", "poses whose centre-frustum contains it"))
cov = {name: 0 for name, _, _ in poses}
unknown_cov = 0
for c in sorted(tuple(np.round(np.asarray(x) / CELL) * CELL) for x in q["sample_cells"]):
    state = "free" if c in free0 else "unknown"
    hits = [name for name, hdg, pitch in poses if frustum_ok(c, hdg, pitch)]
    for name in hits:
        cov[name] += 1
    if state == "unknown" and hits:
        unknown_cov += 1
    print("%-24s %-9s %s" % (str(tuple(round(v, 2) for v in c)), state, ",".join(hits) or "-- none --"))

print("\npose coverage counts over the 22 cells:", cov)
print("unknown cells whose centre is inside at least one used pose: %d / 14" % unknown_cov)
