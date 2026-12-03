import json, pathlib
import numpy as np
from scipy.spatial import cKDTree

root = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results")
RUNS = ["second_gate_v4_20261120/unseen_v4_cell",
        "guarded_fallback_gui_v2_20261119/unseen_guarded",
        "second_gate_v4_20261120/unseen_v4_cell2"]


def resample(poly, step=0.02):
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    out = [poly[0]]
    for i, s in enumerate(seg):
        if s < 1e-9:
            continue
        n = max(1, int(np.ceil(s / step)))
        out.append(poly[i] + (poly[i + 1] - poly[i]) * (np.arange(1, n + 1) / n)[:, None])
    return np.vstack(out)


for rel in RUNS:
    f = root / rel / "global_frames.jsonl"
    if not f.exists():
        continue
    rows = [json.loads(x) for x in f.read_text(encoding="utf-8").splitlines()]
    rows = [r for r in rows if "requested_ref" in r]
    pos = np.array([r["position"] for r in rows], float)
    ref = np.array([r["requested_ref"] for r in rows], float)
    ts = np.array([r.get("time_s") for r in rows], float)
    dense = resample(ref)
    d, _ = cKDTree(dense).query(pos)
    inst = np.linalg.norm(pos - ref, axis=1)
    print(f"\n{rel}: frames {len(pos)} cross med {np.median(d):.3f} max {d.max():.3f} "
          f"| inst med {np.median(inst):.3f} max {inst.max():.3f}")
    for thr in (0.2, 0.4):
        m = d > thr
        if m.any():
            print(f"  cross > {thr}: {m.sum():4d} frames ({m.mean():.1%}), t "
                  f"[{ts[m].min():.1f},{ts[m].max():.1f}], "
                  f"span {np.linalg.norm(pos[m].max(0)-pos[m].min(0)):.2f} m, "
                  f"centroid {pos[m].mean(0).round(2)}")
    i = int(np.argmax(d))
    print(f"  worst frame t={ts[i]:.2f} pos {pos[i].round(2)} ref {ref[i].round(2)}")
