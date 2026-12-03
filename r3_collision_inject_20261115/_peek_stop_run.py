import json, pathlib
d = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\certified_stop_20261120\v0.35_d0.40")
s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
print("result", s.get("result"), "halted", s.get("halted"))
print("stop", json.dumps(s.get("stop"), ensure_ascii=False, indent=1))
print("min_center", s.get("obstacle_min_center_clearance_m"))
fr = [json.loads(x) for x in (d / "global_frames.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
print("frames", len(fr), "keys", [k for k in fr[-1]])
print("phases tail", sorted({f["phase"] for f in fr})[:6])
tail = fr[-1]
print("last", tail["frame"], tail["phase"], "v=%.4f" % (sum(c*c for c in tail["velocity"])**.5),
      "quat", tail.get("quat_wxyz"), "euler", tail.get("euler_deg"))
ev = [json.loads(x) for x in (d / "evidence.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
print("stop events", [e["kind"] for e in ev if e["kind"].startswith(("certified", "stop_entered"))])
for e in ev:
    if e["kind"].startswith(("certified_stop", "stop_entered")):
        print(json.dumps(e, ensure_ascii=False))
