# -*- coding: utf-8 -*-
"""A-item part 2: per-query unknown structure and when each unknown cell turns free."""
import io, json, math, os

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
P = os.path.join(BASE, r"results\guarded_fallback_gui_20261119\visible_guarded\evidence.jsonl")
CELL = 0.75
EYE_FWD, EYE_UP = 0.35, 0.12

records = []
with io.open(P, "r", encoding="utf-8") as fh:
    for line in fh:
        line = line.strip()
        if line:
            records.append(json.loads(line))

free, occ = set(), set()
first_free_at = {}
queries = []
step = 0
for rec in records:
    kind = rec.get("kind")
    if kind == "map_delta":
        step += 1
        for c in rec.get("added_free", []):
            c = tuple(np.round(np.asarray(c) / CELL) * CELL)
            free.add(c)
            first_free_at.setdefault(c, (step, rec.get("frame"), rec.get("tick")))
        for c in rec.get("added_occupied", []):
            occ.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
        for c in rec.get("removed_free", []):
            free.discard(tuple(np.round(np.asarray(c) / CELL) * CELL))
    elif kind in ("guarded_query", "guarded_recheck"):
        pos = np.asarray(rec["position"])
        tgt = np.asarray(rec.get("target", queries[-1]["tgt"] if queries else [1., 0., 0.]))
        h = (tgt - pos)[:2]
        h = h / max(np.linalg.norm(h), 1e-9)
        eye = pos + np.array([h[0] * EYE_FWD, h[1] * EYE_FWD, EYE_UP])
        cells = [tuple(np.round(np.asarray(c) / CELL) * CELL) for c in rec["sample_cells"]]
        behind = [c for c in cells if float((np.asarray(c) - eye)[:2] @ h) <= 0]
        queries.append(dict(kind=kind, pos=pos, tgt=tgt, recorded=(rec["free"], rec["occupied"],
                                                          rec["unknown"]),
                            n=len(cells), behind=len(behind),
                        recheck=kind == "guarded_recheck",
                            cells=cells, horizon=rec.get("horizon_m")))

print("map_delta steps: %d, queries/rechecks: %d" % (step, len(queries)))
print("\nper query: pos, recorded f/o/u, sampled cells, cells behind the eye plane")
for i, q in enumerate(queries, 1):
    print("  %2d %-13s pos=(%7.3f,%8.3f,%6.3f) f/o/u=%d/%d/%d  cells=%2d  behind=%2d  h=%.3f"
          % (i, q["kind"].replace("guarded_", ""), q["pos"][0], q["pos"][1], q["pos"][2],
             q["recorded"][0], q["recorded"][1], q["recorded"][2], q["n"], q["behind"],
             q["horizon"]))

q1 = queries[0]
print("\nfirst-free timing for the 14 unknown cells of query #1")
for c in sorted(q1["cells"]):
    mark = "" if c in q1["cells"] and (c in set().union(*[set()])) else ""
    t = first_free_at.get(c)
    state = "unknown-at-q1"
    print("  %-26s %s" % (str(tuple(round(v, 2) for v in c)),
                          ("first free at delta %d frame %s tick %s" % t) if t else "never free in this run"))
