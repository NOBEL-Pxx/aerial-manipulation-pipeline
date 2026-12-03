from pxr import Usd, UsdGeom, UsdShade

p = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(p)

def show(path):
    prim = stage.GetPrimAtPath(path)
    if not prim:
        print(path, "-> MISSING")
        return
    img = UsdGeom.Imageable(prim)
    print(f"{path}")
    print("   type       :", prim.GetTypeName())
    print("   visibility :", img.GetVisibilityAttr().Get() if img.GetVisibilityAttr() else None)
    print("   purpose    :", img.GetPurposeAttr().Get() if img.GetPurposeAttr() else None)
    api = [a for a in prim.GetAppliedSchemas()]
    if api:
        print("   applied    :", api)
    dc = prim.GetAttribute("primvars:displayColor")
    if dc and dc.IsValid():
        print("   displayColor:", dc.Get())
    mat = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0] if prim else None
    print("   material   :", mat.GetPath().pathString if mat else None)
    print()

show("/World")
show("/World/Collision")
show("/World/Collision/Ground")
show("/World/Collision/Buildings")
show("/World/Collision/Buildings/B0000")

print("=== children of /World ===")
for c in stage.GetPrimAtPath("/World").GetChildren():
    print(" /" + c.GetName(), c.GetTypeName())
