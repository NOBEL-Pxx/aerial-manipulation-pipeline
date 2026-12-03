from pxr import Usd, UsdGeom, Gf, UsdShade

p = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(p)
cache = UsdGeom.XformCache()

print("=== world bbox of /World/GLB ===")
prim = stage.GetPrimAtPath("/World/GLB")
b = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
r = b.ComputeWorldBound(prim).ComputeAlignedRange()
print(" min:", r.GetMin())
print(" max:", r.GetMax())
print(" size:", r.GetSize())

print()
print("=== world bbox of /World/Collision ===")
prim2 = stage.GetPrimAtPath("/World/Collision")
r2 = b.ComputeWorldBound(prim2).ComputeAlignedRange()
print(" min:", r2.GetMin())
print(" max:", r2.GetMax())
print(" size:", r2.GetSize())

print()
print("=== material/displayColor on GLB meshes (first 8) ===")
n = 0
for c in Usd.PrimRange(stage.GetPrimAtPath("/World/GLB")):
    if not c.IsA(UsdGeom.Mesh):
        continue
    m = UsdShade.MaterialBindingAPI(c).ComputeBoundMaterial()[0]
    dc = c.GetAttribute("primvars:displayColor")
    print(f"  {c.GetPath().pathString[:56]:56s} material={m.GetPath().pathString if m else None} displayColor={dc.Get() if dc and dc.IsValid() else None}")
    n += 1
    if n >= 8:
        break

print()
print("=== GLB xform on root ===")
xf = UsdGeom.Xformable(prim)
for op in xf.GetOrderedXformOps():
    print("  ", op.GetOpName(), op.Get())
