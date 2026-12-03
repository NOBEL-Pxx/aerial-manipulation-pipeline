"""阶段 5 · 生成「把实测夹爪轴精确旋到 +X」的修正资产（不硬凑 GRIP_CENTER）.

输入 base 资产（同结构、引用 source）+ 实测 gripper_axis_world（机体 yaw=0 时即世界系），
计算 delta = 从 axis 到 +X 的最小旋转，乘到 MountedArm orient 与 MountJoint.localRot0。
输出新资产（拒绝覆盖），供同一探针复测 ≤2°。
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parent


def quat_to_mat(q: Gf.Quatf) -> np.ndarray:
    qn = np.array([q.GetReal(), *q.GetImaginary()], dtype=float)
    w, x, y, z = qn
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def axis_angle_quat(axis: np.ndarray, angle: float) -> Gf.Quatf:
    axis = axis / np.linalg.norm(axis)
    s = math.sin(angle / 2)
    return Gf.Quatf(math.cos(angle / 2), Gf.Vec3f(*(axis * s)))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--axis", required=True, help="gripper_axis_world: x,y,z")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    axis = np.array([float(v) for v in args.axis.split(",")], dtype=float)
    axis /= np.linalg.norm(axis)
    target = np.array([1.0, 0.0, 0.0])
    cross = np.cross(axis, target)
    dot = float(np.clip(np.dot(axis, target), -1.0, 1.0))
    if np.linalg.norm(cross) < 1e-9:
        delta = Gf.Quatf(1.0, Gf.Vec3f(0, 0, 0)) if dot > 0 else axis_angle_quat(np.array([0, 0, 1.0]), math.pi)
    else:
        delta = axis_angle_quat(cross, math.acos(dot))

    out = Path(args.out)
    if out.exists():
        raise SystemExit("refuse overwrite: " + str(out))
    # 保持「薄层 + 引用 source」结构：复制 base 再改属性，不能用 stage.Export
    # （Export 会把整棵引用展平，产出几百 MB 的胖资产）
    import shutil
    shutil.copyfile(args.base, out)
    stage = Usd.Stage.Open(str(out))
    mount = stage.GetPrimAtPath("/World/Robot/base_link/MountedArm")
    op = next(o for o in UsdGeom.Xformable(mount).GetOrderedXformOps()
              if o.GetOpType() == UsdGeom.XformOp.TypeOrient)
    old = Gf.Quatf(op.Get())
    # Gf 四元数 a*b 作用于局部向量 = R(a)·R(b)·v；模拟器里 mount 存的就是世界朝向，
    # 所以新 mount = delta * old 才能让夹爪轴 = R(delta)·axis_old = +X。
    # （实测对照：p90 候选 delta=R_z(+90) 用 delta*old，量出 R_z(+90)·(+Y)=−X ✓）
    new = delta * old
    op.Set(new)
    joint = UsdPhysics.FixedJoint(stage.GetPrimAtPath("/World/Robot/base_link/MountedArm/MountJoint"))
    joint.CreateLocalRot0Attr().Set(new)
    stage.GetRootLayer().customLayerData = dict(
        base_asset=str(args.base),
        correction_axis=Gf.Vec3d(*[float(v) for v in axis]),
        correction_target=Gf.Vec3d(1.0, 0.0, 0.0),
        correction_angle_deg=float(math.degrees(math.acos(dot))),
        old_quaternion_wxyz=Gf.Vec4d(float(old.GetReal()), *[float(v) for v in old.GetImaginary()]),
        new_quaternion_wxyz=Gf.Vec4d(float(new.GetReal()), *[float(v) for v in new.GetImaginary()]),
        candidate_only=True)
    stage.GetRootLayer().Save()
    print(json.dumps({"out": str(out), "correction_deg": math.degrees(math.acos(dot)),
                      "new_quat": [new.GetReal(), *new.GetImaginary()]}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
