from pxr import Usd, UsdGeom, Gf

path = r"C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(path)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

hits = []
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if r.IsEmpty():
        continue
    mn, mx = r.GetMin(), r.GetMax()
    # 天山堂实测范围 x[54.5,163.7] y[-592.5,-500.2]
    if mn[0] > 40 and mx[0] < 180 and mn[1] > -610 and mx[1] < -490 and mx[2] < 40:
        hits.append((prim.GetName(), (mn[0], mn[1], mn[2]), (mx[0], mx[1], mx[2])))

print("candidates:", len(hits))
for name, mn, mx in hits[:12]:
    print("%-24s min=(%.1f,%.1f,%.1f) max=(%.1f,%.1f,%.1f)" % (name, mn[0], mn[1], mn[2], mx[0], mx[1], mx[2]))
