# -*- coding: utf-8 -*-
"""列出 USD 校园场景里各 Mesh 的世界 AABB 中心（USD 坐标），用于 4 锚点定位。"""
import sys
from pxr import Usd, UsdGeom, Gf

USD = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
stage = Usd.Stage.Open(USD)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])

rows = []
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    box = cache.ComputeWorldBound(prim)
    r = box.ComputeAlignedRange()
    mn, mx = r.GetMin(), r.GetMax()
    if mn == mx:
        continue
    c = (mn + mx) * 0.5
    sz = mx - mn
    area = sz[0] * sz[1]
    rows.append((area, prim.GetName(), c, sz, prim.GetPath().pathString))

rows.sort(key=lambda t: -t[0])
print("mesh count", len(rows))
for area, name, c, sz, path in rows[:30]:
    print("%-28s c=(%.1f,%.1f,%.1f) size=(%.1f,%.1f,%.1f) area=%.0f  %s"
          % (name[:28], c[0], c[1], c[2], sz[0], sz[1], sz[2], area, path))

# 关键字命中
for kw in ("tianshan", "kunlun", "museum", "library", "tushuguan", "canteen", "gym", "stadium"):
    hits = [r for r in rows if kw in r[1].lower()]
    if hits:
        print("---", kw)
        for area, name, c, sz, path in hits[:4]:
            print("   %-30s c=(%.1f,%.1f,%.1f) size=(%.1f,%.1f,%.1f)" % (name[:30], c[0], c[1], c[2], sz[0], sz[1], sz[2]))
