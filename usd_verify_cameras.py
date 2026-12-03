"""Read the file back fresh and verify every camera actually points where it should."""
from pxr import Usd, UsdGeom, Gf

P = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(P)

EXPECT = {
    "CampusView":   Gf.Vec3d(-20, -270, 5),
    "CampusFacade": Gf.Vec3d(45.6, -162.9, 8),
    "CampusTop":    Gf.Vec3d(0, -250, 0),
    "CampusDrone":  Gf.Vec3d(45.6, -162.9, 8),
}

print("=== read-back verification ===")
ok_all = True
for path, target in EXPECT.items():
    prim = stage.GetPrimAtPath("/World/Cameras/" + path)
    if not prim:
        print(f"  {path}: MISSING")
        ok_all = False
        continue
    cam = UsdGeom.Camera(prim)
    m = cam.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    eye = Gf.Vec3d(m.ExtractTranslation())

    # camera looks down local -Z, which is the negated third column of the matrix
    fwd = -Gf.Vec3d(m[0][2], m[1][2], m[2][2]).GetNormalized()
    to_t = (target - eye).GetNormalized()
    cosang = Gf.Dot(fwd, to_t)
    ang = 3.14159265 - __import__("math").acos(max(-1, min(1, cosang)))
    ang_deg = abs(__import__("math").degrees(__import__("math").acos(max(-1, min(1, cosang)))))
    fl = cam.GetFocalLengthAttr().Get()
    hfov = 2 * __import__("math").degrees(__import__("math").atan(18.0 / fl)) if fl else None

    flag = "OK" if ang_deg < 1.0 else "BAD"
    if ang_deg >= 1.0:
        ok_all = False
    print(f"  {path:14s} eye=({eye[0]:7.1f},{eye[1]:7.1f},{eye[2]:6.1f}) "
          f"dist_to_target={(target-eye).GetLength():7.1f} m  "
          f"aim_error={ang_deg:5.2f}deg  f={fl:.0f}mm hfov={hfov:.1f}deg  {flag}")

print()
print("=== scene integrity ===")
meshes = sum(1 for p in stage.Traverse() if p.IsA(UsdGeom.Mesh))
cams = sum(1 for p in stage.Traverse() if p.IsA(UsdGeom.Camera))
print("  meshes:", meshes, "(expected 256)")
print("  cameras:", cams, "(expected 4)")
print("  GLB children:", len(stage.GetPrimAtPath("/World/GLB").GetChildren()))
print("  Collision buildings:", len(stage.GetPrimAtPath("/World/Collision/Buildings").GetChildren()))
print()
print("ALL_CAMERAS_AIMED:" , ok_all)
