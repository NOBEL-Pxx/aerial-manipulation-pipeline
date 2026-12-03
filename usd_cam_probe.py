from pxr import Usd, UsdGeom, Gf

p = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(p)

print("=== all Camera prims in stage ===")
cams = []
for prim in stage.Traverse():
    if prim.IsA(UsdGeom.Camera):
        cams.append(prim)
print("count:", len(cams))
for c in cams:
    print("  ", c.GetPath().pathString)

print()
print("=== root-level children (session/sublayer indicators) ===")
for c in stage.GetPseudoRoot().GetChildren():
    print("  /" + c.GetName(), c.GetTypeName())

print()
print("=== stage metadata ===")
print("  defaultPrim    :", stage.GetDefaultPrim().GetPath().pathString if stage.GetDefaultPrim() else None)
print("  upAxis         :", UsdGeom.GetStageUpAxis(stage))
print("  metersPerUnit  :", UsdGeom.GetStageMetersPerUnit(stage))
print("  root layer     :", stage.GetRootLayer().identifier)
print("  subLayers      :", stage.GetRootLayer().subLayerPaths)
