"""Aggregate the barrier sweep and the false-alarm trials into one table."""
import json, os, glob

OUT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\sweep_out"
BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
RUNS = [
    ("b_dist16", "16 m", "0"),
    ("b_dist20", "20 m", "0"),
    ("b_dist24", "24 m", "0"),
    ("b_dist28", "28 m", "0"),   # published S2, copied in if absent
    ("b_dist34", "34 m", "0"),
    ("b_side_m2", "28 m", "-2.0"),
    ("b_side_p2", "28 m", "2.0"),
    ("b_side_p4", "28 m", "4.0"),
    ("fa_k0", "none", "-"),
    ("fa_k1", "none", "-"),
    ("fa_k2", "none", "-"),
    ("fa_k3", "none", "-"),
]

def load(tag):
    p = os.path.join(OUT, f"{tag}.json")
    if os.path.exists(p):
        return json.load(open(p, encoding="utf-8"))
    q = os.path.join(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划",
                     "collision_S2_static" if tag == "b_dist28" else "", "summary.json")
    if tag == "b_dist28" and os.path.exists(q):
        return json.load(open(q, encoding="utf-8"))
    return None

rows, missing = [], []
for tag, dist, side in RUNS:
    s = load(tag)
    if s is None:
        missing.append(tag); continue
    cp = os.path.join(BASE, f"sweep_{tag}", "contact_probe.json")
    if tag == "b_dist28" and not os.path.exists(cp):
        cp = os.path.join(BASE, "collision_S2_static", "contact_probe.json")
    n_ev = force = None
    if os.path.exists(cp):
        c = json.load(open(cp, encoding="utf-8"))
        ev = c.get("events", [])
        n_ev = len(ev)
        force = max((e.get("net_force_N", 0) for e in ev), default=0.0)
    rows.append(dict(tag=tag, dist=dist, side=side, passed=s.get("passed"),
                     result=s.get("result"),
                     clearance=s.get("obstacle_min_center_clearance_m"),
                     bldg=s.get("building_min_center_clearance_m"),
                     occ=s.get("occupied_voxels"), free=s.get("known_free_voxels"),
                     gate=s.get("gate_counts"), forced=s.get("gate_forced"),
                     fpr=s.get("false_pass_rate"), contacts=n_ev, peak=force))

hdr = f"{'run':<11}{'dist':>6}{'side':>7}{'clear':>8}{'contact':>9}{'occ':>6}{'free':>7}{'blocked':>9}{'undec':>7}{'forced':>7}"
print(hdr); print("-" * len(hdr))
for r in rows:
    g = r["gate"] or {}
    cv = r["clearance"] or 0
    cv_s = "  n/a  " if cv > 1e5 else f"{cv:7.3f}"
    print(f"{r['tag']:<11}{r['dist']:>6}{r['side']:>7}{cv_s}"
          f"{str(r['contacts']):>9}"
          f"{str(r['occ']):>6}{str(r['free']):>7}"
          f"{g.get('blocked', 0):>9}{g.get('undecidable', 0):>7}{str(r['forced']):>7}")
print("\nmissing:", missing)
json.dump(rows, open(os.path.join(OUT, "sweep_table.json"), "w", encoding="utf-8"),
          ensure_ascii=False, indent=1)
