from pxr import Usd, UsdGeom

p = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(p)

meshes, colliders, xforms = [], [], []
for prim in stage.Traverse():
    if prim.IsA(UsdGeom.Mesh):
        meshes.append(prim.GetPath().pathString)
    if prim.HasAPI("PhysicsCollisionAPI") or prim.GetTypeName() == "CollisionAPI":
        colliders.append(prim.GetPath().pathString)
    if prim.IsA(UsdGeom.Xform):
        xforms.append(prim.GetPath().pathString)

print("default_prim =", stage.GetDefaultPrim().GetPath().pathString if stage.GetDefaultPrim() else None)
print("total_prims  =", sum(1 for _ in stage.Traverse()))
print("meshes       =", len(meshes))
print("colliders    =", len(colliders))
print()
print("=== top-level prims ===")
for c in stage.GetPseudoRoot().GetChildren():
    print(" /" + c.GetName(), "| type:", c.GetTypeName())
print()
print("=== mesh paths (first 40) ===")
for m in meshes[:40]:
    print(" ", m)
print()
print("=== collider paths (first 40) ===")
for c in colliders[:40]:
    print(" ", c)
