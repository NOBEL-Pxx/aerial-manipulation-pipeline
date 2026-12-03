import json, os, math, glob

ROOT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\campus_wm_v5_jitter1m"
BASE = (40.4649, -144.9366, 8.0)

rows = []
for s in range(1, 7):
    d = os.path.join(ROOT, "seed%d" % s)
    p = os.path.join(d, "summary.json")
    if not os.path.exists(p):
        rows.append({"seed": s, "missing": True})
        continue
    with open(p, "r", encoding="utf-8") as f:
        j = json.load(f)
    g = j.get("goal")
    if g:
        dh = math.hypot(g[0] - BASE[0], g[1] - BASE[1])
        dz = g[2] - BASE[2]
    else:
        dh = dz = None
    gc = j.get("gate_counts") or {}
    rows.append({
        "seed": s,
        "passed": j.get("passed"),
        "result": j.get("result"),
        "goal": g,
        "disp_h": dh,
        "disp_z": dz,
        "g_clear": gc.get("clear"),
        "g_blocked": gc.get("blocked"),
        "g_undec": gc.get("undecidable"),
        "forced": j.get("gate_forced"),
        "degraded": j.get("degraded_count"),
        "fpr": j.get("false_pass_rate"),
        "fpr_n": j.get("false_pass_samples"),
        "cost": j.get("observe_cost_ratio"),
        "clearance": j.get("obstacle_min_center_clearance_m"),
        "ierr": j.get("inspection_error_m"),
        "rerr": j.get("return_error_m"),
        "a4": j.get("a4_same_window_regressions"),
        "occ": j.get("occupied"),
        "free": j.get("known_free"),
        "obs": len(j.get("observe_actions") or []),
    })

hdr = "%-4s %-6s %-9s %-8s %-8s %-12s %-6s %-6s %-10s %-9s %-9s %-6s" % (
    "seed", "passed", "result", "disp_h", "disp_z", "gates(c/b/u)", "forced", "degr", "fpr(n)", "cost", "clear", "ierr")
print(hdr)
print("-" * len(hdr))
for r in rows:
    if r.get("missing"):
        print("%-4d MISSING" % r["seed"])
        continue
    gates = "%d/%d/%d" % (r["g_clear"], r["g_blocked"], r["g_undec"])
    fpr = "%.3f(%d)" % (r["fpr"], r["fpr_n"]) if r["fpr"] is not None else "None"
    print("%-4d %-6s %-9s %-8.3f %-8.3f %-12s %-6s %-6s %-10s %-9.6f %-9.4f %-6s" % (
        r["seed"], str(r["passed"]), str(r["result"]), r["disp_h"], r["disp_z"],
        gates, str(r["forced"]), str(r["degraded"]), fpr, r["cost"], r["clearance"],
        ("%.5f" % r["ierr"]) if r["ierr"] is not None else "None"))

print()
print("=== T4 perturbation validity (fallback rate) ===")
valid = [r for r in rows if not r.get("missing") and r["disp_h"] is not None and r["disp_h"] > 0.15]
print("seeds effectively perturbed (>0.15 m): %d / 6" % len(valid))
for r in rows:
    if r.get("missing"):
        continue
    flag = "OK" if (r["disp_h"] or 0) > 0.15 else "FALLBACK"
    print("  seed%d  disp_h=%.3f m  z=%.3f  %s" % (r["seed"], r["disp_h"] or -1, r["disp_z"] or 0, flag))

print()
print("=== T1/T2/T3 ===")
n = len([r for r in rows if not r.get("missing")])
ok = len([r for r in rows if not r.get("missing") and r["passed"] is True])
deg = len([r for r in rows if not r.get("missing") and (r["degraded"] or 0) >= 1])
f0 = len([r for r in rows if not r.get("missing") and r["fpr"] == 0.0])
print("T1 pass rate      : %d/%d  (need >=4/6)  -> %s" % (ok, n, "PASS" if ok >= 4 else "FAIL"))
print("T2 degraded >=1   : %d/%d  (need >=5/6)  -> %s" % (deg, n, "PASS" if deg >= 5 else "FAIL"))
print("T3 fpr all 0.0    : %d/%d  (need 6/6)    -> %s" % (f0, n, "PASS" if f0 == n else "FAIL"))
print("T4 perturbed      : %d/6   (need >=5/6)  -> %s" % (len(valid), "PASS" if len(valid) >= 5 else "FAIL"))

print()
print("=== spread of key metrics ===")
for k in ("forced", "degraded", "cost", "clearance", "ierr"):
    vals = [r[k] for r in rows if not r.get("missing") and r[k] is not None]
    if vals:
        print("  %-10s min=%.6g max=%.6g range=%.6g" % (k, min(vals), max(vals), max(vals) - min(vals)))
