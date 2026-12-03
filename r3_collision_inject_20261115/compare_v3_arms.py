import json, math, os, collections

D = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\v3_visible_causal_20261120"
ARMS = ("visible_v2_brake", "visible_v3_brake")

out = {}
for arm in ARMS:
    base = os.path.join(D, arm)
    rows = [json.loads(l) for l in open(os.path.join(base, "global_frames.jsonl"), encoding="utf-8") if l.strip()]
    cert = next(i for i, r in enumerate(rows) if r.get("phase") == "certify_stop")
    counts = collections.Counter()
    gate = collections.Counter()
    rules = collections.Counter()
    with open(os.path.join(base, "evidence.jsonl"), encoding="utf-8") as f:
        for line in f:
            try:
                rec = json.loads(line)
            except Exception:
                continue
            kind = rec.get("kind")
            counts[kind] += 1
            if kind in ("coverage_query", "guard_query", "guarded_query"):
                gate[rec.get("verdict")] += 1
                rules[rec.get("rule")] += 1
    rec_ = dict(
        frames_total=len(rows),
        certify_start_frame=rows[cert][0] if False else rows[cert]["frame"],
        certify_start_idx=cert,
        last_frame=rows[-1]["frame"],
        stop_position=[round(x, 4) for x in rows[-1]["position"]],
        refusal_position=[round(x, 4) for x in rows[cert - 1]["position"]],
        contact_frames=sum(1 for r in rows if r.get("contact_frames")),
        query_verdicts=dict(gate),
        rules=dict(rules),
        evidence_kinds={k: v for k, v in counts.items() if v},
    )
    out[arm] = rec_
    print(arm)
    for k, v in rec_.items():
        print("  ", k, v)

a, b = out[ARMS[0]], out[ARMS[1]]
d_ref = math.dist(a["refusal_position"], b["refusal_position"])
print("\nrefusal positions differ by %.4f m" % d_ref)
print("stop positions differ by %.4f m" % math.dist(a["stop_position"], b["stop_position"]))
print("frames: %d vs %d" % (a["frames_total"], b["frames_total"]))
print("certify refusals at global frames: %d vs %d" % (a["certify_start_frame"], b["certify_start_frame"]))
