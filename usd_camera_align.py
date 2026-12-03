# 把 USD 里的 /World/Cameras/CampusView 改成与 Unity ShotCameraRig 的 campus 档同一机位。
# 换算关系（项目内已验证）：Unity_x = USD_x + 179.6; Unity_y = USD_z; Unity_z = USD_y + 541.75
import math
from pxr import Usd, UsdGeom, Gf

P = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"

# Unity campus 档实测值（来自 results_player23.log 的 [R3Shot] preset campus）
uc_eye = (339.7, 59.8, 209.4)
uc_look = (249.7, 11.8, -30.6)

def u2usd(v):
    return Gf.Vec3d(v[0] - 179.6, v[2] - 541.75, v[1])

pos = u2usd(uc_eye)
tgt = u2usd(uc_look)
fwd = (tgt - pos).GetNormalized()

# Unity 垂直 FOV 默认 60°，画面 aspect 1.2169 -> 水平 FOV
ASPECT = 1716.0 / 1410.0
hfov = 2.0 * math.atan(math.tan(math.radians(30.0)) * ASPECT)
focal = 18.0 / math.tan(hfov / 2.0)

zax = -fwd                                  # 相机 +Z = 视线反方向
up_hint = Gf.Vec3d(0, 0, 1)
xax = (up_hint ^ zax).GetNormalized()
yax = (zax ^ xax).GetNormalized()

m = Gf.Matrix4d()
m.SetRow(0, Gf.Vec4d(xax[0], xax[1], xax[2], 0))
m.SetRow(1, Gf.Vec4d(yax[0], yax[1], yax[2], 0))
m.SetRow(2, Gf.Vec4d(zax[0], zax[1], zax[2], 0))
m.SetRow(3, Gf.Vec4d(pos[0], pos[1], pos[2], 1))

stage = Usd.Stage.Open(P)
prim = stage.GetPrimAtPath("/World/Cameras/CampusView")
cam = UsdGeom.Camera(prim)

before_pos = cam.ComputeLocalToWorldTransform(0.0).ExtractTranslation()
before_fwd = cam.ComputeLocalToWorldTransform(0.0).ExtractRotationQuat().Transform(Gf.Vec3d(0, 0, -1))
print("BEFORE pos=(%.2f, %.2f, %.2f) fwd=(%.3f, %.3f, %.3f) focal=%.2f"
      % (before_pos[0], before_pos[1], before_pos[2], before_fwd[0], before_fwd[1], before_fwd[2],
         cam.GetFocalLengthAttr().Get()))

attr = prim.GetAttribute("xformOp:transform")
attr.Set(m)
cam.GetFocalLengthAttr().Set(float(focal))
stage.Save()

# 回读（重新打开文件，不复用内存里的 stage）
stage2 = Usd.Stage.Open(P)
prim2 = stage2.GetPrimAtPath("/World/Cameras/CampusView")
cam2 = UsdGeom.Camera(prim2)
w = cam2.ComputeLocalToWorldTransform(0.0)
p2 = w.ExtractTranslation()
f2 = w.ExtractRotationQuat().Transform(Gf.Vec3d(0, 0, -1))
print("AFTER  pos=(%.2f, %.2f, %.2f) fwd=(%.3f, %.3f, %.3f) focal=%.2f hfov=%.2fdeg"
      % (p2[0], p2[1], p2[2], f2[0], f2[1], f2[2], cam2.GetFocalLengthAttr().Get(),
         math.degrees(hfov)))

# 与 Unity 目标比对（换算回 Unity 坐标）
print("target Unity eye=(%.1f, %.1f, %.1f) -> USD=(%.2f, %.2f, %.2f)"
      % (uc_eye[0], uc_eye[1], uc_eye[2], pos[0], pos[1], pos[2]))
err = (p2 - pos).GetLength()
print("position error = %.4f m" % err)
