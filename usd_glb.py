from pxr import Usd, UsdGeom

p = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(p)

print("=== /World/GLB subtree ===")
prim = stage.GetPrimAtPath("/World/GLB")
if not prim:
    print("MISSING")
else:
    print("type:", prim.GetTypeName(), "| children:", len(prim.GetChildren()))
    cnt = 0
    for c in Usd.PrimRange(prim):
        path = c.GetPath().pathString
        t = c.GetTypeName()
        img = UsdGeom.Imageable(c)
        vis = img.GetVisibilityAttr().Get() if img.GetVisibilityAttr() else None
        if t in ("Mesh", "Xform", "Scope") or cnt < 12:
            print(f"  {path:60s} {t:8s} vis={vis}")
        cnt += 1
        if cnt > 30:
            print("  ... (truncated)")
            break
    print("total descendants:", sum(1 for _ in Usd.PrimRange(prim)))

print()
print("=== counts of invisible meshes ===")
inv = 0
vis = 0
for c in stage.Traverse():
    if c.IsA(UsdGeom.Mesh):
        img = UsdGeom.Imageable(c)
        v = img.GetVisibilityAttr().Get() if img.GetVisibilityAttr() else None
        if v == "invisible":
            inv += 1
        else:
            vis += 1
print("invisible meshes:", inv)
print("visible   meshes:", vis)
