"""S2 负向注入轮：接触时间线与轨迹摘要。只读，不改任何产物。"""

import json
import sys
from pathlib import Path

import numpy as np

RUN = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\collision_S2_static")


def main():
    probe = json.loads((RUN / "contact_probe.json").read_text(encoding="utf-8"))
    print("== contact_probe.json ==")
    print("keys:", list(probe.keys()))
    for k, v in probe.items():
        if not isinstance(v, list):
            print(f"  {k} = {v}")
    events = probe.get("events") or probe.get("contacts") or []
    print("listed events:", len(events))
    if events:
        print("first:", json.dumps(events[0], ensure_ascii=False))
        print("last :", json.dumps(events[-1], ensure_ascii=False))
        frames = [e["frame"] for e in events if isinstance(e.get("frame"), (int, float))]
        if frames:
            print(f"frame span: {min(frames)} -> {max(frames)}  ({max(frames)-min(frames)} frames)")

    f = np.load(RUN / "flight.npy")
    print("\n== flight.npy ==")
    print("shape:", f.shape, f.dtype)
    print("first:", np.round(f[0], 3), "last:", np.round(f[-1], 3))
    step = np.linalg.norm(np.diff(f, axis=0), axis=1)
    print(f"median step: {np.median(step):.4f} m  max step: {step.max():.4f} m at frame {int(np.argmax(step))}")
    print(f"z range: {f[:,2].min():.3f} .. {f[:,2].max():.3f}")

    stall = step < 1e-3
    best = run_len = 0
    best_start = 0
    for i, s in enumerate(stall):
        if s:
            run_len += 1
            if run_len > best:
                best, best_start = run_len, i - run_len + 1
        else:
            run_len = 0
    print(f"max stall run: {best} frames, frames {best_start}..{best_start + best - 1 if best else best_start}")

    summary = json.loads((RUN / "summary.json").read_text(encoding="utf-8"))
    print("\n== summary.json (authoritative) ==")
    for k in ("passed", "result", "goal", "facade", "inspection_error_m", "return_error_m",
              "obstacle_min_center_clearance_m", "building_min_center_clearance_m",
              "occupied_voxels", "known_free_voxels", "gate_counts", "gate_forced",
              "degraded_count", "observe_drift_m", "false_pass_rate"):
        if k in summary:
            print(f"  {k} = {summary[k]}")
    print("  events kinds:", [e.get("kind") for e in summary.get("events", [])])


if __name__ == "__main__":
    sys.exit(main())
