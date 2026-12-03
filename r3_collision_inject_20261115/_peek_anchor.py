import json, pathlib, numpy as np
root = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\fixed_anchor_audit_20261120")
for name in ("fixed_anchor", "fixed_anchor_delay02", "moving_anchor"):
    rows = [json.loads(l) for l in (root/name/"global_frames.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
    print("===", name, "n", len(rows), rows[0]["phase"], "->", rows[-1]["phase"])
    for r in rows[::12][:1]:
        pass
    # find first frame with phase == first hold (guard_wait>0) then report speed profile
    gw = [r for r in rows if r.get("guard_wait", 0) > 0]
    if not gw:
        print("no guard frames"); continue
    f0 = gw[0]["frame"]
    print("refusal frame", f0, "speed", round(float(np.linalg.norm(gw[0]["velocity"])), 4))
    for r in rows:
        if r["frame"] in (f0, f0+6, f0+12, f0+24, f0+48, f0+96, f0+180, f0+240, f0+300):
            print("  ", r["frame"], r["phase"], "v=%.4f" % float(np.linalg.norm(r["velocity"])),
                  "poserr=%.4f" % float(np.linalg.norm(np.array(r["position"])-np.array(r["requested_ref"]))), "cf", r["contact_frames"])
    # convergence stats over all frames
    v = np.array([np.linalg.norm(r["velocity"]) for r in rows])
    print("  min speed after refusal", round(float(v.min()),4), "last speed", round(float(v[-1]),4))
