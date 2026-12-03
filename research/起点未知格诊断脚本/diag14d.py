# -*- coding: utf-8 -*-
"""A-item part 4: correct-heading counterfactuals + cross-run check of the 3 blocker cells."""
import io, json, math, os

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
ROOT = os.path.join(BASE, r"results\guarded_fallback_gui_20261119")
CELL = 0.75
RADIUS = 0.55
EYE_FWD, EYE_UP = 0.35, 0.12

BLOCKERS = [(0.0, 0.0, 7.5), (0.0, 0.75, 7.5), (0.0, 0.75, 8.25), (0.0, -1.5, 8.25)]


def load(run):
    p = os.path.join(ROOT, run, "evidence.jsonl")
    recs = []
    with io.open(p, "r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                recs.append(json.loads(line))
    return recs


def replay(recs):
    """Return list of query states with the map as it stood at that record."""
    free, occ, states, heading = set(), set(), [], np.array([0.269, -0.963])
    for r in recs:
        k = r.get("kind")
        if k == "map_delta":
            for c in r.get("added_free", []):
                free.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
            for c in r.get("added_occupied", []):
                occ.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
            for c in r.get("removed_free", []):
                free.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
        elif k in ("guarded_query", "guarded_recheck"):
            if "target" in r:
                h = np.asarray(r["target"])[:2] - np.asarray(r["position"])[:2]
                heading = h / max(np.linalg.norm(h), 1e-9)
            states.append(dict(kind=k, pos=np.asarray(r["position"]), heading=heading.copy(),
                               hz=float(r.get("horizon_m", .8833)),
                               free=set(free), occ=set(occ),
                               cells=[tuple(np.round(np.asarray(c) / CELL) * CELL)
                                      for c in r["sample_cells"]]))
    return states


def variants(pos, heading, hz, tgt_dist=None):
    offs_all = np.array([(x, y, z) for x in (-RADIUS, 0., RADIUS)
                         for y in (-RADIUS, 0., RADIUS)
                         for z in (-RADIUS, 0., RADIUS)])
    endpoint = pos + np.r_[heading * hz, 0.]
    centers = np.linspace(pos, endpoint, max(2, int(hz / .2) + 1))
    base_pts = (centers[:, None] + offs_all).reshape(-1, 3)
    rel = base_pts - pos
    along = rel[:, :2] @ heading
    perp = np.array([-heading[1], heading[0]])
    lat = rel[:, :2] @ perp
    snap = lambda pts: {tuple(np.round(p / CELL) * CELL) for p in pts}
    out = {}
    out["as_implemented"] = snap(base_pts)
    out["centerline"] = snap(centers)
    out["no_rear_cell"] = snap(base_pts[along >= -0.30])
    out["no_rear_half"] = snap(base_pts[along >= 0.05])
    out["r030"] = snap((centers[:, None] + 0. * offs_all).reshape(-1, 3))
    return out


def verdict(cells, s):
    b = len(cells & s["occ"])
    u = len(cells - s["occ"] - s["free"])
    v = "blocked" if b else ("undecidable" if u else "clear")
    return v, b, u, cells - s["occ"] - s["free"]


states = replay(load("visible_guarded"))
print("queries: %d" % len(states))

names = ["as_implemented", "centerline", "no_rear_cell", "no_rear_half", "r030"]
print("\nvariant sweep over the recorded map history (prefix per query: c=clear, u=undecidable, b=blocked)")
for name in names:
    seq, lasts = [], None
    for s in states:
        v, b, u, unk = verdict(variants(s["pos"], s["heading"], s["hz"])[name], s)
        seq.append(v[0])
        lasts = (v, u, unk)
    print("  %-15s %s" % (name, "".join(seq)))

# which cells block, under as-implemented, at the last query
s = states[-1]
cells = variants(s["pos"], s["heading"], s["hz"])["as_implemented"]
v, b, u, unk = verdict(cells, s)
print("\nlast query verdict=%s unknown=%d cells=%s" % (v, u, sorted(unk)))

print("\ncross-run: are the blocker cells free in the disable runs that reached the goal?")
for run in ("visible_disable", "unseen_disable", "late12_disable", "visible_guarded"):
    with io.open(os.path.join(ROOT, run, "known_free_voxels.json"), "r", encoding="utf-8") as fh:
        free = {tuple(np.round(np.asarray(c) / CELL) * CELL) for c in json.load(fh)}
    with io.open(os.path.join(ROOT, run, "occupied_voxels.json"), "r", encoding="utf-8") as fh:
        occ = {tuple(np.round(np.asarray(c) / CELL) * CELL) for c in json.load(fh)}
    marks = []
    for c in BLOCKERS:
        marks.append("%s:%s" % (str(c), "free" if c in free else "occ" if c in occ else "unknown"))
    print("  %-16s nfree=%6d  %s" % (run, len(free), "  ".join(marks)))

# did the guarded run ever translate?
fl = np.load(os.path.join(ROOT, "visible_guarded", "flight.npy"))
xy = np.asarray(fl)[:, :2]
print("\nvisible_guarded flight: %d samples, xy span %.3f m, z range %.3f-%.3f"
      % (len(fl), float(np.max(np.linalg.norm(xy - xy[0], axis=1))),
         float(np.min(fl[:, 2])), float(np.max(fl[:, 2]))))
