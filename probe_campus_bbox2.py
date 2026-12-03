import sys
from pxr import Usd, UsdGeom, Gf

path = sys.argv[1] if len(sys.argv) > 1 else r"C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(path)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])

xs, ys, zs = [], [], []
big = []
count = 0
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    count += 1
    rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if rng.IsEmpty():
        continue
    mn, mx = rng.GetMin(), rng.GetMax()
    xs += [mn[0], mx[0]]; ys += [mn[1], mx[1]]; zs += [mn[2], mx[2]]
    sx, sy, sz = mx[0]-mn[0], mx[1]-mn[1], mx[2]-mn[2]
    if sz > 4.0:
        big.append((prim.GetName(), round(sx,1), round(sy,1), round(sz,1),
                    (round(mn[0],1), round(mn[1],1), round(mn[2],1)),
                    (round(mx[0],1), round(mx[1],1), round(mx[2],1))))

print("meshes=%d" % count)
if xs:
    print("world x [%.1f, %.1f]" % (min(xs), max(xs)))
    print("world y [%.1f, %.1f]" % (min(ys), max(ys)))
    print("world z [%.1f, %.1f]" % (min(zs), max(zs)))
print("tall meshes (z>4m) = %d" % len(big))
for b in sorted(big, key=lambda t: -t[3])[:12]:
    print(b)
