# -*- coding: utf-8 -*-
"""Summarise the sensing sweep: four facades, one barrier each, perception on.

Reads sweep_out/s_k*.json plus each run's contact_probe.json and prints one
row per facade so the four can be compared without opening run folders.
"""
import json
from pathlib import Path

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "sweep_out"
TAGS = [f"s_k{i}" for i in range(4)]

rows = []
for tag in TAGS:
    f = OUT / f"{tag}.json"
    if not f.exists():
        rows.append({"tag": tag, "status": "missing"})
        continue
    j = json.loads(f.read_text(encoding="utf-8"))
    probe = BASE / f"sweep_{tag}" / "contact_probe.json"
    cp = json.loads(probe.read_text(encoding="utf-8")) if probe.exists() else {}
    gc = j.get("gate_counts") or {}
    rows.append({
        "tag": tag,
        "z": (j.get("goal") or [None, None, None])[2],
        "len_m": round(float((j.get("initial_prediction") or {}).get("length_m") or 0), 1),
        "passed": j.get("passed"),
        "result": j.get("result"),
        "clearance": round(float(j.get("obstacle_min_center_clearance_m") or 0), 4),
        "bldg": round(float(j.get("building_min_center_clearance_m") or 0), 4),
        "occ": j.get("occupied_voxels"),
        "free": j.get("known_free_voxels"),
        "clear": gc.get("clear", 0),
        "blocked": gc.get("blocked", 0),
        "undec": gc.get("undecidable", 0),
        "forced": j.get("gate_forced"),
        "drift": round(float(j.get("observe_drift_m") or 0), 4),
        "insp_err": round(float(j.get("inspection_error_m") or 0), 4),
        "ret_err": round(float(j.get("return_error_m") or 0), 4),
        "events": cp.get("contact_events"),
        "force": cp.get("max_net_force_N"),
    })

hdr = ("tag", "z", "len", "pass", "result", "clear", "occ", "free",
       "C/B/U", "forced", "drift", "ev", "force")
print("{:<6}{:<5}{:<7}{:<7}{:<9}{:<8}{:<6}{:<6}{:<11}{:<7}{:<8}{:<5}{}".format(*hdr))
for r in rows:
    if r.get("status") == "missing":
        print(f"{r['tag']:<6}(missing)")
        continue
    cb = f"{r['clear']}/{r['blocked']}/{r['undec']}"
    print("{:<6}{:<5}{:<7}{:<7}{:<9}{:<8}{:<6}{:<6}{:<11}{:<7}{:<8}{:<5}{}".format(
        r["tag"], r["z"], r["len_m"], str(r["passed"]), str(r["result"]),
        r["clearance"], r["occ"], r["free"], cb, r["forced"], r["drift"],
        str(r["events"]), str(r["force"])))

out = OUT / "facade_sense_table.json"
out.write_text(json.dumps(rows, indent=2, ensure_ascii=False), encoding="utf-8")
print(f"\nwritten {out}  ({out.stat().st_size} B)")
