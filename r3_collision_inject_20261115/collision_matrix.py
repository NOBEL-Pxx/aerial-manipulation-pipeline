"""三判据 × 三场景对照表。只读既有产物，不改判据。

用法：python collision_matrix.py <run10> <run11> <S2>
"""

import json
import sys
from pathlib import Path

import numpy as np

RUNS = {
    "S0/S1 正向 (run10)": r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\isaac_accept_run10",
    "S1 正向 (run11)": r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\isaac_accept_run11",
    "S2 负向 (WM_STATIC)": r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\collision_S2_static",
}


def load(run):
    run = Path(run)
    out = {}
    for name in ("summary.json", "physics_accept.json", "contact_probe.json"):
        p = run / name
        if p.exists():
            try:
                out[name] = json.loads(p.read_text(encoding="utf-8"))
            except Exception as exc:  # noqa: BLE001
                out[name] = {"_error": str(exc)}
    return out


def row(label, d):
    s = d.get("summary.json", {})
    a = d.get("physics_accept.json", {})
    c = d.get("contact_probe.json", {})
    p1 = a.get("P1_penetration", {})
    pg = a.get("P1_geometry", {})
    sb = pg.get("single_boxes", {})
    mesh = pg.get("mesh", {})
    return {
        "scenario": label,
        "passed": s.get("passed"),
        "result": s.get("result"),
        "voxels_n": s.get("occupied_voxels"),
        "voxel_hit_frames": p1.get("hit_frames"),
        "voxel_min_dist_m": p1.get("min_dist"),
        "geom_inside_frames": sb.get("inside_frames"),
        "geom_building_min_m": pg.get("by_class", {}).get("building", {}).get("min_dist"),
        "geom_mesh_min_m": mesh.get("min_dist"),
        "obstacle_center_clear_m": s.get("obstacle_min_center_clearance_m"),
        "contact_events": c.get("contact_events"),
        "contact_peak_N": c.get("max_net_force_N"),
        "gate_forced": s.get("gate_forced"),
        "gate_counts": s.get("gate_counts"),
    }


def barrier_center(run):
    """复算 campus_inspection.py:213-216 的未建图障碍中心。"""
    s = json.loads(Path(run, "summary.json").read_text(encoding="utf-8"))
    goal = np.asarray(s["goal"], dtype=float)
    route0 = np.asarray(s["original_route"][0], dtype=float)
    home = np.load(Path(run, "flight.npy"))[0].astype(float)
    start = np.r_[home[:2], goal[2]]
    d = route0[:2] - start[:2]
    d /= np.linalg.norm(d)
    step = min(28., .55 * np.linalg.norm(route0 - start))
    return start + np.r_[d * step, 0.], float(step)


def main():
    data = {k: load(v) for k, v in RUNS.items()}
    rows = [row(k, v) for k, v in data.items()]

    keys = ["passed", "result", "voxels_n", "voxel_hit_frames", "voxel_min_dist_m",
            "geom_inside_frames", "geom_building_min_m", "geom_mesh_min_m",
            "obstacle_center_clear_m", "contact_events", "contact_peak_N",
            "gate_forced", "gate_counts"]
    print("| 字段 | " + " | ".join(r["scenario"] for r in rows) + " |")
    print("|---|" + "---|" * len(rows))
    for k in keys:
        cells = []
        for r in rows:
            v = r[k]
            if isinstance(v, float):
                cells.append(f"{v:.4g}")
            else:
                cells.append(str(v))
        print(f"| {k} | " + " | ".join(cells) + " |")

    b, step = barrier_center(RUNS["S2 负向 (WM_STATIC)"])
    print(f"\n障碍中心（复算）= [{b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}]，沿航线偏移 {step:.1f} m，尺寸 5x5x8")
    probe = data["S2 负向 (WM_STATIC)"]["contact_probe.json"]
    first = probe.get("events", [{}])[0]
    pos = np.asarray(first.get("pos", [0, 0, 0]), dtype=float)
    rel = pos - b
    print(f"首撞帧 {first.get('frame')} 位置 = {np.round(pos,3).tolist()}")
    print(f"  相对障碍中心 = {np.round(rel,3).tolist()}  (盒半宽 x/y=2.5, z=4.0)")
    print(f"  该点在盒外距离 = {max(abs(rel[0])-2.5, abs(rel[1])-2.5, abs(rel[2])-4.0, 0):.3f} m")

    Path(RUNS["S2 负向 (WM_STATIC)"], "collision_matrix.json").write_text(
        json.dumps({"rows": rows, "barrier_center": b.tolist(), "barrier_step_m": step,
                    "first_contact": first}, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n写入 collision_matrix.json")


if __name__ == "__main__":
    sys.exit(main())
