"""Create a 0-degree mount candidate (target configuration); never overwrite the 90° asset.

0° = 臂根安装偏航为 0、home 位形下夹爪标称朝向与机体 +X（飞行正方向）一致。
做法：引用同一个 source USD，保持 MountedArm orient 与 MountJoint.localRot0 为源值（不加 -90° delta），
校验 12 rigid bodies / 6 revolute joints 不变，写 customLayerData 记录来源与 delta=0。
"""
from pathlib import Path
import hashlib
import json

from pxr import Gf, Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).parent
source = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd")
out = ROOT / "assets/mounted_arl_so101_down_yaw_m0_candidate.usda"
out.parent.mkdir(exist_ok=True)
if out.exists():
    raise RuntimeError("Candidate already exists; refusing to overwrite " + str(out))

stage = Usd.Stage.CreateNew(str(out))
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
root = UsdGeom.Xform.Define(stage, "/World/Robot")
root.GetPrim().GetReferences().AddReference(str(source))
stage.SetDefaultPrim(root.GetPrim())

mount = stage.GetPrimAtPath("/World/Robot/base_link/MountedArm")
op = next(op for op in UsdGeom.Xformable(mount).GetOrderedXformOps()
          if op.GetOpType() == UsdGeom.XformOp.TypeOrient)
old = Gf.Quatf(op.Get())
# 0° 目标：不加任何 delta，保持源资产安装朝向
op.Set(old)
joint = UsdPhysics.FixedJoint(stage.GetPrimAtPath("/World/Robot/base_link/MountedArm/MountJoint"))
joint.CreateLocalRot0Attr().Set(old)

body_count = sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in stage.Traverse())
joint_count = sum(p.IsA(UsdPhysics.RevoluteJoint) for p in stage.Traverse())
assert body_count == 12 and joint_count == 6, (body_count, joint_count)
stage.GetRootLayer().customLayerData = dict(
    source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
    mount_yaw_delta_deg=0.0,
    target_configuration="0deg (gripper home faces body +X)",
    candidate_only=True,
)
stage.GetRootLayer().Save()
print(json.dumps(dict(candidate=str(out), bodies=body_count, revolute_joints=joint_count,
                      old_quaternion_wxyz=[old.GetReal(), *old.GetImaginary()],
                      new_quaternion_wxyz=[old.GetReal(), *old.GetImaginary()],
                      mount_yaw_delta_deg=0.0, original_asset_modified=False), indent=2))
