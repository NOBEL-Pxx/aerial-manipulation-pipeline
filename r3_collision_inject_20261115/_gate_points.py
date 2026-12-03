"""Print every gate decision with its coverage, verdict and predicted clearance."""
import json
import sys
from pathlib import Path

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
SRC = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\collision_S2b_sensing\summary.json")

def dump(tag, path):
    if not path.exists():
        print(f"{tag:12s} MISSING {path}")
        return []
    d = json.loads(path.read_text(encoding="utf-8"))
    ev = [e for e in d.get("events", []) if e.get("kind") == "gate"]
    rows = []
    for i, e in enumerate(ev, 1):
        rows.append((i, e.get("gate"), e.get("coverage"), e.get("predicted_clearance_m"),
                     e.get("segment"), e.get("position")))
    print(f"--- {tag}: {len(rows)} gate decisions, counts={d.get('gate_counts')} forced={d.get('gate_forced')}")
    for r in rows:
        pos = r[5]
        poss = "None" if pos is None else "[" + ",".join(f"{v:7.3f}" for v in pos) + "]"
        cov = "None" if r[2] is None else f"{r[2]:.4f}"
        prd = "None" if r[3] is None else f"{r[3]:.4f}"
        print(f"  {tag}#{r[0]:<2d} {str(r[1]):<12s} cov={cov:<8s} pred={prd:<8s} seg={str(r[4]):<5s} pos={poss}")
    return rows

allrows = []
for tag, p in [("S2b", SRC)] + [(f"s_k{k}", BASE / f"sweep_s_k{k}" / "summary.json") for k in range(4)]:
    rows = dump(tag, p)
    allrows += [(tag,) + r for r in rows]

print("\n=== coverage distribution ===")
covs = sorted(r[3] for r in allrows if r[3] is not None)
print(f"n={len(covs)} min={covs[0]:.4f} max={covs[-1]:.4f}")
for lo in [0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60]:
    n = sum(1 for c in covs if lo <= c < lo + 0.05)
    print(f"  [{lo:.2f},{lo+0.05:.2f}) : {n}")

print("\n=== verdict by coverage side of 0.40 ===")
for side, cond in [("below", lambda c: c < 0.40), ("above", lambda c: c >= 0.40)]:
    cnt = {}
    for r in allrows:
        if r[3] is None:
            continue
        if cond(r[3]):
            cnt[r[2]] = cnt.get(r[2], 0) + 1
    print(f"  {side}: {cnt}")
