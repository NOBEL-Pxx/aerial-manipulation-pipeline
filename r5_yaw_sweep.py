"""阶段 5 · 0° 朝向扫描（六行，真轴门）：源资产 / 0° / +90° / −90° / 180° / 旧 90° legacy.

门 = `gripper_axis_world` 与机体 +X 的完整三维夹角 ≤2°（yaw 冻结为 0，故近似用 acos(axis_x)）。
`approach_direction`（水平投影）与 `mount_angle_vs_body_x_deg` 只作诊断，不参与 best/gate。
新资产不覆盖任何现有资产；旧 90° legacy 只读测量。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parent
SOURCE = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd")
PY = sys.executable


def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def build_candidate(tag: str, yaw_deg: float) -> Path:
    out = ROOT / "assets" / f"yaw_probe_{tag}_candidate.usda"
    if out.exists():
        return out
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/World/Robot")
    root.GetPrim().GetReferences().AddReference(str(SOURCE))
    stage.SetDefaultPrim(root.GetPrim())
    mount = stage.GetPrimAtPath("/World/Robot/base_link/MountedArm")
    op = next(o for o in UsdGeom.Xformable(mount).GetOrderedXformOps()
              if o.GetOpType() == UsdGeom.XformOp.TypeOrient)
    old = Gf.Quatf(op.Get())
    delta = Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw_deg)).GetQuat())
    new = delta * old
    op.Set(new)
    joint = UsdPhysics.FixedJoint(stage.GetPrimAtPath("/World/Robot/base_link/MountedArm/MountJoint"))
    joint.CreateLocalRot0Attr().Set(new)
    stage.GetRootLayer().customLayerData = dict(source_sha256=sha(SOURCE), mount_yaw_delta_deg=float(yaw_deg),
                                                candidate_only=True, tag=tag)
    stage.GetRootLayer().Save()
    return out


def axis_angle(axis) -> float | None:
    if not axis or len(axis) < 3:
        return None
    x = max(-1.0, min(1.0, float(axis[0])))
    return math.degrees(math.acos(x))


def run_probe(tag: str, asset: Path, out_dir: Path) -> dict:
    folder = out_dir / tag
    folder.mkdir(parents=True, exist_ok=True)
    if (folder / "summary.json").exists():
        raise RuntimeError("refuse overwrite: " + str(folder))
    cmd = [PY, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--physical-grasp", "--grasp-1p7", "--grip-adaptive", "--hover-controller", "v3",
           "--follower-asset", str(asset), "--grasp-seed", "4801", "--grasp-jitter", ".003",
           "--grasp-output", str(folder), "--hold", "0"]
    (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    t0 = time.time()
    with (folder / "console.log").open("w", encoding="utf-8") as fh:
        proc = subprocess.run(cmd, cwd=ROOT, stdout=fh, stderr=subprocess.STDOUT, timeout=1800)
    s = {}
    if (folder / "summary.json").exists():
        s = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    ax = s.get("gripper_axis_world")
    return {"tag": tag, "asset": str(asset), "asset_sha256": sha(asset),
            "exit": proc.returncode, "wall_s": round(time.time() - t0, 1),
            "gripper_axis_world": ax, "axis_vs_body_x_deg": axis_angle(ax),
            "approach_direction_world": s.get("approach_direction_world"),
            "mount_angle_vs_body_x_deg": s.get("mount_angle_vs_body_x_deg"),
            "pass_": s.get("pass_"), "lift_min_mm": s.get("lift_min_mm"),
            "hold_slip_mm": s.get("hold_relative_slip_mm"),
            "contact_pct": s.get("bilateral_contact_pct"),
            "grip_center_final_error_mm": s.get("grip_center_final_error_mm")}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", default=str(ROOT / "results" / "r5_yaw0" / "sweep"))
    ap.add_argument("--wait-pid", type=int, default=0)
    args = ap.parse_args()
    out = Path(args.out_dir)
    if (out / "result.json").exists():
        raise SystemExit("refuse overwrite: " + str(out / "result.json"))
    out.mkdir(parents=True, exist_ok=True)

    if args.wait_pid:
        import psutil
        while any(p.pid == args.wait_pid for p in psutil.process_iter()):
            time.sleep(10)

    p90 = build_candidate("p90", 90.0)
    m90n = build_candidate("m90n", -90.0)
    m180 = build_candidate("m180", 180.0)
    m0 = ROOT / "assets" / "mounted_arl_so101_down_yaw_m0_candidate.usda"
    m90_legacy = ROOT / "assets" / "mounted_arl_so101_down_yaw_m90_candidate.usda"

    plan = [("source_no_delta", SOURCE), ("m0_current", m0), ("p90_new", p90),
            ("m90_new", m90n), ("m180_new", m180), ("m90_legacy", m90_legacy)]
    rows = []
    for tag, asset in plan:
        rows.append(run_probe(tag, asset, out))
        print(json.dumps(rows[-1], ensure_ascii=False), flush=True)

    cand = [r for r in rows if r["axis_vs_body_x_deg"] is not None]
    best = min(cand, key=lambda r: r["axis_vs_body_x_deg"]) if cand else None
    notes = ["门 = gripper_axis_world vs 机体 +X 三维夹角 ≤2°；yaw 冻结为 0，故用 acos(axis_x) 计算。",
             "approach_direction / mount_angle 只作诊断，不参与 best/gate。",
             "source_no_delta 与 m0_current 的 mount 四元数相同（同一朝向，两行不重复计数）。",
             "m90_new 与 m90_legacy 同为 −90° 构造（确定性重复，不作两次独立证据）。"]
    result = {"task": "0deg orientation sweep (6 rows, true-axis gate)",
              "probe_sha256": sha(ROOT / "grasp_1p7.py"),
              "rows": rows, "best": best, "notes": notes,
              "gate": {"target_deg": 2.0, "best_within_gate": bool(best and best["axis_vs_body_x_deg"] <= 2.0)},
              "honesty": "若六行全部 >2°，停手改 approach=-rf[:,2] 定义，不用 GRIP_CENTER 凑。"}
    (out / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print("BEST", json.dumps(best, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
