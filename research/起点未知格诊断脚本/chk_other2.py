# -*- coding: utf-8 -*-
"""Check whether the other two guarded runs share the same first-query structure."""
import io, json, os

import numpy as np

ROOT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\guarded_fallback_gui_20261119"

for run in ("unseen_guarded", "late12_guarded"):
    p = os.path.join(ROOT, run, "evidence.jsonl")
    with io.open(p, "r", encoding="utf-8") as fh:
        recs = [json.loads(l) for l in fh if l.strip()]
    q = next(r for r in recs if r.get("kind") == "guarded_query")
    cells = [tuple(np.round(np.asarray(c) / .75) * .75) for c in q["sample_cells"]]
    print("%-14s pos=%s f/o/u=%d/%d/%d cells=%d horizon=%.4f" %
          (run, np.round(q["position"], 3), q["free"], q["occupied"], q["unknown"],
           len(cells), q["horizon_m"]))
    qs = [r for r in recs if r.get("kind") in ("guarded_query", "guarded_recheck")]
    print("   queries/rechecks=%d  last unknown=%d" % (len(qs), qs[-1]["unknown"]))
    fl = np.load(os.path.join(ROOT, run, "flight.npy"))
    xy = np.asarray(fl)[:, :2]
    print("   flight xy span=%.3f m, z %.3f-%.3f" %
          (float(np.max(np.linalg.norm(xy - xy[0], axis=1))), float(fl[:, 2].min()),
           float(fl[:, 2].max())))
