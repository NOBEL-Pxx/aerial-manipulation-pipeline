"""Create a new referenced candidate; never overwrite the confirmed asset."""
from pathlib import Path
import hashlib,json
from pxr import Usd,UsdGeom,UsdPhysics,Gf
ROOT=Path(__file__).parent
source=Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd')
out=ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda';out.parent.mkdir(exist_ok=True)
if out.exists():
    raise RuntimeError('Candidate already exists; refusing to overwrite '+str(out))
stage=Usd.Stage.CreateNew(str(out));UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z);UsdGeom.SetStageMetersPerUnit(stage,1.)
root=UsdGeom.Xform.Define(stage,'/World/Robot');root.GetPrim().GetReferences().AddReference(str(source));stage.SetDefaultPrim(root.GetPrim())
mount=stage.GetPrimAtPath('/World/Robot/base_link/MountedArm')
op=next(op for op in UsdGeom.Xformable(mount).GetOrderedXformOps() if op.GetOpType()==UsdGeom.XformOp.TypeOrient)
old=Gf.Quatf(op.Get());delta=Gf.Quatf(Gf.Rotation(Gf.Vec3d(0.,0.,1.),-90.).GetQuat());new=delta*old
op.Set(new)
joint=UsdPhysics.FixedJoint(stage.GetPrimAtPath('/World/Robot/base_link/MountedArm/MountJoint'))
joint.CreateLocalRot0Attr().Set(new)
body_count=sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in stage.Traverse())
joint_count=sum(p.IsA(UsdPhysics.RevoluteJoint) for p in stage.Traverse())
assert body_count==12 and joint_count==6,(body_count,joint_count)
stage.GetRootLayer().customLayerData=dict(source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),mount_yaw_delta_deg=-90.,candidate_only=True)
stage.GetRootLayer().Save()
print(json.dumps(dict(candidate=str(out),bodies=body_count,revolute_joints=joint_count,
    old_quaternion_wxyz=[old.GetReal(),*old.GetImaginary()],new_quaternion_wxyz=[new.GetReal(),*new.GetImaginary()],
    mount_fixed_joint_updated=True,original_asset_modified=False),indent=2))
