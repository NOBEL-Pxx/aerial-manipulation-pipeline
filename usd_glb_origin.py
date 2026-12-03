from pxr import Usd, UsdGeom

p = "C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(p)
b = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

TARGET = (0.0, 0.0)
hits = []
summary = []

root = stage.GetPrimAtPath("/World/GLB")
for c in root.GetChildren():
    if not c.IsA(UsdGeom.Mesh):
        continue
    r = b.ComputeWorldBound(c).ComputeAlignedRange()
    if r.IsEmpty():
        continue
    mn, mx = r.GetMin(), r.GetMax()
    covers = (mn[0] <= TARGET[0] <= mx[0]) and (mn[1] <= TARGET[1] <= mx[1])
    summary.append((c.GetName(), mn, mx, covers))
    if covers:
        hits.append(c.GetName())

print("GLB mesh count:", len(summary))
print()
print("meshes whose XY bbox covers the drone start (0,0):", len(hits))
for h in hits[:10]:
    print("   ", h)
print()
print("first 6 bboxes:")
for name, mn, mx, cv in summary[:6]:
    print(f"  {name[:46]:46s} min=({mn[0]:8.1f},{mn[1]:8.1f},{mn[2]:6.1f}) max=({mx[0]:8.1f},{mx[1]:8.1f},{mx[2]:6.1f})")
print()
# nearest mesh centre to origin
def d2(mn, mx):
    cx = (mn[0] + mx[0]) / 2
    cy = (mn[1] + mx[1]) / 2
    return (cx * cx + cy * cy) ** 0.5, cx, cy

near = sorted(summary, key=lambda s: d2(s[1], s[2]))
print("nearest 6 meshes to origin:")
for name, mn, mx, cv in near[:6]:
    dd, cx, cy = d2(mn, mx)
    print(f"  {name[:40]:40s} centre=({cx:8.1f},{cy:8.1f}) dist={dd:8.1f} m")
