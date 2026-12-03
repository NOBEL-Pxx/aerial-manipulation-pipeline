import json, pathlib
import numpy as np

root = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results")
run = root / "second_gate_v4_20261120" / "unseen_v4_cell"
rows = []
for line in (run / "global_frames.jsonl").read_text(encoding="utf-8").splitlines():
    fr = json.loads(line)
    if "requested_ref" not in fr:
        continue
    rows.append((fr.get("time_s"), fr.get("phase"), fr["position"], fr["requested_ref"]))
ts = np.array([r[0] for r in rows], float)
pos = np.array([r[2] for r in rows], float)
ref = np.array([r[3] for r in rows], float)
ph = [r[1] for r in rows]
inst = np.linalg.norm(pos - ref, axis=1)
print("frames", len(rows), "phases", sorted(set(ph)))
print("inst max", inst.max().round(4), "median", np.median(inst).round(4))
for p in sorted({x for x in ph if x}):
    m = np.array([x == p for x in ph])
    print(f"  {p:16s} n={m.sum():5d} inst_max={inst[m].max():.4f} inst_med={np.median(inst[m]):.4f}")
# where does the deviation sit?  time range of frames above thresholds
for thr in (0.2, 0.5, 1.0):
    m = inst > thr
    if m.any():
        print(f"  inst > {thr}: {m.sum()} frames, t in [{ts[m].min():.2f}, {ts[m].max():.2f}], "
              f"frac {m.mean():.2%}")
# reference travel direction on the legs: does the ref fold back?
seg = np.linalg.norm(np.diff(ref, axis=0), axis=1)
print("ref path length", seg.sum().round(3), "endpoint spread", np.linalg.norm(ref[-1] - ref[0]).round(3))
