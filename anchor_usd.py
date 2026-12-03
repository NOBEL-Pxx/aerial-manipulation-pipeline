import sys
from pxr import Usd, UsdGeom, Gf

USD = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(USD)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

rows = []
def walk(prim, depth=0):
    if prim.GetTypeName() == "Mesh":
        img = UsdGeom.Imageable(prim)
        if not img or img.ComputeVisibility() == UsdGeom.Tokens.invisible:
            return
        r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if r.IsEmpty():
            return
        mn, mx = r.GetMin(), r.GetMax()
        size = mx - mn
        ctr = (mn + mx) / 2.0
        vol = size[0] * size[1] * size[2]
        pts = 0
        pm = UsdGeom.Mesh(prim)
        if pm:
            pts = len(pm.GetPointsAttr().Get() or [])
        rows.append((prim.GetPath().pathString, ctr, size, vol, pts))
    for ch in prim.GetChildren():
        walk(ch, depth + 1)

walk(stage.GetPrimAtPath("/World"))
rows.sort(key=lambda t: -t[3])
print("mesh prims:", len(rows))
for path, ctr, size, vol, pts in rows[:40]:
    print("%-58s c=(%.1f,%.1f,%.1f) s=(%.1f,%.1f,%.1f) vol=%.0f pts=%d"
          % (path[-58:], ctr[0], ctr[1], ctr[2], size[0], size[1], size[2], vol, pts))
