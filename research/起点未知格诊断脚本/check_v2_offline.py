# -*- coding: utf-8 -*-
"""Replay the recorded map history and run the real v2 guard on every recorded query.

Read-only: no simulation, no result files touched. Purpose is to confirm the new
rule authorizes the recorded start state before spending GPU time on a GUI run.
"""
import io, json, os, sys

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
sys.path.insert(0, BASE)
from guarded_inspection import guarded_motion_evidence as v1
from guarded_inspection_v2 import guarded_motion_evidence as v2

ROOT = os.path.join(BASE, r"results\guarded_fallback_gui_20261119")
CELL = 0.75


def load(run):
    with io.open(os.path.join(ROOT, run, "evidence.jsonl"), "r", encoding="utf-8") as fh:
        return [json.loads(l) for l in fh if l.strip()]


def replay(recs, run):
    free, occ, states = set(), set(), []
    for r in recs:
        k = r.get("kind")
        if k == "map_delta":
            for c in r.get("added_free", []):
                free.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
            for c in r.get("added_occupied", []):
                occ.add(tuple(np.round(np.asarray(c) / CELL) * CELL))
        elif k in ("guarded_query", "guarded_recheck") and "target" in r:
            states.append(dict(seq=r.get("sequence"), kind=k,
                               pos=np.asarray(r["position"]),
                               tgt=np.asarray(r["target"]),
                               vel=np.asarray(r.get("velocity", [0., 0., 0.])),
                               free=set(free), occ=set(occ)))
    return states


for run in ("visible_guarded", "unseen_guarded", "late12_guarded"):
    states = replay(load(run), run)
    print("\n== %s : %d recorded queries ==" % (run, len(states)))
    for fn, tag in ((v1, "v1"), (v2, "v2")):
        seq = []
        for s in states:
            r = fn(s["pos"], s["tgt"], s["vel"], s["occ"], s["free"])
            seq.append(r["verdict"][0])
        print("  %s verdicts: %s" % (tag, "".join(seq)))
    r = v2(states[0]["pos"], states[0]["tgt"], states[0]["vel"],
           states[0]["occ"], states[0]["free"])
    print("  v2 first query: verdict=%s corridor %d/%d free, unknown=%d, "
          "envelope unknown=%d, unverified=%d, occupied=%d"
          % (r["verdict"], r["corridor_free"], r["corridor_total"],
             r["corridor_unknown"], r["unknown"], r["unverified"], r["occupied"]))
    rl = v2(states[-1]["pos"], states[-1]["tgt"], states[-1]["vel"],
            states[-1]["occ"], states[-1]["free"])
    print("  v2 last  query: verdict=%s corridor %d/%d free, unknown=%d, "
          "envelope unknown=%d, unverified=%d"
          % (rl["verdict"], rl["corridor_free"], rl["corridor_total"],
             rl["corridor_unknown"], rl["unknown"], rl["unverified"]))
