"""阶段 5 · 把朝向扫描结果整理成「六行轴表」（新门：gripper_axis_world vs 机体 +X ≤2°）.

只读 sweep/*/summary.json 与 command.json；输出 results/r5_yaw0/sweep/axis_table.json。

注：yaw 被冻结控制器硬锁为 0，故机体 +X ≈ 世界 +X；夹角用 acos(axis_x) 计算，
并在表里注明这一前提（不拿 approach 投影当门）。
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SWEEP = ROOT / "results" / "r5_yaw0" / "sweep"


def angle_deg(axis) -> float | None:
    if not axis or len(axis) < 3:
        return None
    x = max(-1.0, min(1.0, float(axis[0])))
    return math.degrees(math.acos(x))


def row(tag: str, folder: Path) -> dict:
    s = {}
    if (folder / "summary.json").exists():
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    asset = None
    sha = None
    cj = folder / "command.json"
    if cj.exists():
        cmd = json.loads(cj.read_text(encoding="utf-8"))
        if "--follower-asset" in cmd:
            asset = cmd[cmd.index("--follower-asset") + 1]
            p = Path(asset)
            if not p.is_absolute():
                p = ROOT / p
            if p.exists():
                sha = hashlib.sha256(p.read_bytes()).hexdigest()
    axis = s.get("gripper_axis_world")
    return {"row": tag, "asset": asset, "asset_sha256": sha,
            "gripper_axis_world": axis,
            "axis_vs_body_x_deg": angle_deg(axis),
            "approach_direction_world": s.get("approach_direction_world"),
            "mount_angle_vs_body_x_deg": s.get("mount_angle_vs_body_x_deg"),
            "pass_": s.get("pass_"), "lift_min_mm": s.get("lift_min_mm"),
            "contact_pct": s.get("bilateral_contact_pct")}


def main() -> int:
    rows = []
    specs = [("m0_existing(源资产同朝向)", SWEEP / "m0_existing"),
             ("m90_legacy", SWEEP / "m90_legacy"),
             ("p90_new", SWEEP / "p90_new"),
             ("m180_new", SWEEP / "m180_new")]
    for tag, folder in specs:
        if folder.exists():
            rows.append(row(tag, folder))
    # 首轮 m0 探针（同资产、不同目录）作为交叉参考
    first = ROOT / "results" / "r5_yaw0" / "grasp_seed_4801b"
    if first.exists():
        rows.append(row("m0_first_run(cross-check)", first))

    candidates = [r for r in rows if r.get("axis_vs_body_x_deg") is not None]
    best = min(candidates, key=lambda r: r["axis_vs_body_x_deg"]) if candidates else None
    out = {"gate": "gripper_axis_world vs body +X, acos(axis_x) <= 2 deg (yaw locked 0)",
           "note": "源资产与当前 m0 的 mount quaternion 完全相同，故合并为一行（m0_existing）。",
           "rows": rows,
           "best": best,
           "best_within_gate": bool(best and best["axis_vs_body_x_deg"] <= 2.0)}
    (SWEEP / "axis_table.json").write_text(json.dumps(out, ensure_ascii=False, indent=2),
                                           encoding="utf-8")
    print(json.dumps(out["rows"], ensure_ascii=False, indent=1), flush=True)
    print("BEST", json.dumps(best, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
