import json, pathlib
base = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\stop_margin_audit_20261119\baseline")
rows = [json.loads(l) for l in (base/"global_frames.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
idx = {r["frame"]: r for r in rows}
for f in (3530, 3537, 3560, 3600, 3650, 3700, 3716, 3732, 3760, 3800, 3900, 4016):
    r = idx.get(f)
    if not r: continue
    print(f, r["phase"], "gw", r["guard_wait"], "cf", r["contact_frames"])
    print("   pos", [round(x,3) for x in r["position"]], "vel", [round(x,3) for x in r["velocity"]])
    print("   req", [round(x,3) for x in r["requested_ref"]], "app", [round(x,3) for x in r["applied_ref"]], "refv", [round(x,3) for x in r["ref_velocity"]])
