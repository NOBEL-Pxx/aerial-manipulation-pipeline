"""Rewrite the camera presets using an explicit orthonormal basis.

SetLookAt returns the world->camera matrix (translation -R^T*eye), which is not
what xformOp:transform wants. Build camera->world directly instead:
  local +Z = away from the view direction, local +X = right, local +Y = up.
"""
from pxr import Usd, UsdGeom, Gf
import math

P = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"

# (name, eye, target, up, focal_mm, description)
PRESETS = [
    ("CampusView",   (130, 20, 100),  (-20, -270, 5),    (0, 0, 1), 24.0,
     "验收主视图：朝南俯瞰校园建筑群"),
    ("CampusFacade", (40.5, -130, 10), (45.6, -162.9, 8), (0, 0, 1), 35.0,
     "巡检目标正面：对准 osm_232146105 建筑"),
    ("CampusTop",    (0, -250, 620),  (0, -250, 0),      (0, -1, 0), 35.0,
     "全局俯视图"),
    ("CampusDrone",  (40.5, -144.9, 12), (45.6, -162.9, 8), (0, 0, 1), 35.0,
     "机载视角：从巡检点朝目标建筑看"),
]


def camera_to_world(eye_t, target_t, up_t):
    eye = Gf.Vec3d(*eye_t)
    target = Gf.Vec3d(*target_t)
    up = Gf.Vec3d(*up_t)

    z = (eye - target).GetNormalized()          # local +Z points backwards
    x = Gf.Cross(up, z)
    if x.GetLength() < 1e-9:
        raise ValueError("up vector parallel to view direction")
    x = x.GetNormalized()
    y = Gf.Cross(z, x).GetNormalized()

    return Gf.Matrix4d(
        (x[0], y[0], z[0], 0.0),
        (x[1], y[1], z[1], 0.0),
        (x[2], y[2], z[2], 0.0),
        (eye[0], eye[1], eye[2], 1.0),
    )


stage = Usd.Stage.Open(P)
if stage.GetPrimAtPath("/World/Cameras"):
    stage.RemovePrim("/World/Cameras")
UsdGeom.Xform.Define(stage, "/World/Cameras")

before_mesh = sum(1 for p in stage.Traverse() if p.IsA(UsdGeom.Mesh))

for name, eye, target, up, fl, desc in PRESETS:
    path = f"/World/Cameras/{name}"
    cam = UsdGeom.Camera.Define(stage, path)
    prim = cam.GetPrim()
    prim.SetCustomData({"purpose": desc})

    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    op = xf.AddTransformOp()
    op.Set(camera_to_world(eye, target, up))

    cam.CreateFocalLengthAttr(fl)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 20000.0))
    cam.CreateHorizontalApertureAttr(36.0)
    cam.CreateVerticalApertureAttr(20.25)

after_mesh = sum(1 for p in stage.Traverse() if p.IsA(UsdGeom.Mesh))
stage.GetRootLayer().Save()

print("saved:", P)
print("meshes before/after:", before_mesh, after_mesh)
print("cameras:", len(PRESETS))
