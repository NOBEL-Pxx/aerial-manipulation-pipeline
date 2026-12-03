import json, math, os
ROOT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\certified_stop_20261120"
for cell in ("v0.70_d0.70", "v0.70_d1.00", "v1.00_d1.00"):
    with open(os.path.join(ROOT, cell, "summary.json"), encoding="utf-8") as f:
        s = json.load(f)
    stop = s.get("stop") or {}
    print(cell, "result", s.get("result"), "certified", stop.get("certified"), "timeout", stop.get("timeout"))
    rows = [json.loads(l) for l in open(os.path.join(ROOT, cell, "global_frames.jsonl"), encoding="utf-8") if l.strip()]
    seg = [r for r in rows if r.get("phase") == "certify_stop"]
    anchor = seg[0]["position"]
    t0 = seg[0]["time_s"]
    print("  window frames", len(seg), "dur", round(seg[-1]["time_s"] - t0, 2))
    for r in seg[-6:]:
        v = math.hypot(*r["velocity"])
        e = math.dist(r["position"], anchor)
        print(f"   t={r['time_s']-t0:6.2f} v={v:.4f} err={e:.4f} cf={r.get('contact_frames')}")
