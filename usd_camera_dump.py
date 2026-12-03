import math
from pxr import Usd, UsdGeom, Gf

P = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(P)
print("stage ok, default prim:", stage.GetDefaultPrim().GetPath())

for prim in stage.Traverse():
    if prim.IsA(UsdGeom.Camera):
        cam = UsdGeom.Camera(prim)
        fl = cam.GetFocalLengthAttr().Get()
        ha = cam.GetHorizontalApertureAttr().Get()
        va = cam.GetVerticalApertureAttr().Get()
        m = cam.ComputeLocalToWorldTransform(0.0)
        pos = m.ExtractTranslation()
        # 相机本地看 -Z
        fwd = m.ExtractRotationQuat().Transform(Gf.Vec3d(0, 0, -1))
        print("\n%s" % prim.GetPath())
        print("  focal=%.2f horizAp=%.2f vertAp=%.2f" % (fl, ha, va))
        print("  pos=(%.2f, %.2f, %.2f)  fwd=(%.3f, %.3f, %.3f)" % (pos[0], pos[1], pos[2], fwd[0], fwd[1], fwd[2]))
        print("  xformOps:")
        for op in cam.GetXformOpOrderAttr().Get() or []:
            print("    %s = %s" % (op, prim.GetAttribute(op).Get()))
        print("  parent=%s  parent_xformOpOrder=%s" % (
            prim.GetParent().GetPath(),
            prim.GetParent().GetXformOpOrderAttr().Get()))
