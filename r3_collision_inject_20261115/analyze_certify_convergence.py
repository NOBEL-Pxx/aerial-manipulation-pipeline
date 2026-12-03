import json, math, os, sys

RUN = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\certified_stop_20261120\v0.35_d0.40"
EPS_V, EPS_P = 0.02, 0.05

rows = []
with open(os.path.join(RUN, "global_frames.jsonl"), encoding="utf-8") as f:
    for line in f:
        line = line.strip()
        if line:
            rows.append(json.loads(line))

print("frames", len(rows), "phases", sorted({r.get("phase") for r in rows}))
# locate certify_stop start
idx = next(i for i, r in enumerate(rows) if r.get("phase") == "certify_stop")
print("first certify frame idx", idx, "frame", rows[idx]["frame"], "t", rows[idx]["time_s"])

seg = rows[idx:]
anchor_frozen = seg[0]["position"]
anchor_prereg = seg[0]["requested_ref"]
print("anchor_frozen", [round(x, 4) for x in anchor_frozen])
print("anchor_prereg", [round(x, 4) for x in anchor_prereg])
print("positions differ by", round(math.dist(anchor_frozen, anchor_prereg), 4), "m")

t0 = seg[0]["time_s"]
first_v = first_p = first_both = None
max_err = 0.0
max_err_t = None
contact_first = None
for r in seg:
    t = r["time_s"] - t0
    v = math.hypot(*r["velocity"])
    e = math.dist(r["position"], anchor_frozen)
    if e > max_err:
        max_err, max_err_t = e, t
    if first_v is None and v <= EPS_V:
        first_v = t
    if first_p is None and e <= EPS_P:
        first_p = t
    if first_both is None and v <= EPS_V and e <= EPS_P:
        first_both = t
    if contact_first is None and r.get("contact_frames"):
        contact_first = t

print(f"t to eps_v {first_v}  t to eps_p {first_p}  t to both {first_both}")
print(f"overshoot max_err {max_err:.4f} at t {max_err_t}")
print("first contact in window at t", contact_first)

# attitude at key instants
def att(r):
    return [round(x, 4) for x in r.get("euler_deg", [])]
print("euler at certify start", att(seg[0]))
last = seg[-1]
print("euler at end", att(last), "quat", [round(x, 5) for x in last.get("quat_wxyz", [])])
print("end speed", round(math.hypot(*last["velocity"]), 5), "end err", round(math.dist(last["position"], anchor_frozen), 5))

# convergence trace sampled every 0.5 s
trace = []
for r in seg:
    t = r["time_s"] - t0
    if not trace or t - trace[-1][0] >= 0.5:
        trace.append((round(t, 2), round(math.hypot(*r["velocity"]), 4),
                      round(math.dist(r["position"], anchor_frozen), 4)))
print("trace", trace)
