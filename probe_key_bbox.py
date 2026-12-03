# -*- coding: utf-8 -*-
"""打印关键要素的世界 bbox（Unity 口径），用于与影像手工比对定标。"""
from pxr import Usd, UsdGeom

stage = Usd.Stage.Open(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd")
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
UX, UZ = 179.6, 541.75
keys = ["sports_fields", "tianshan", "kunlun", "osm_232146096", "museum", "Green", "terrain_campus"]
for key in keys:
    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Mesh) and key in prim.GetName():
            r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if r.IsEmpty():
                continue
            mn, mx = r.GetMin(), r.GetMax()
            print("%-42s Unity x[%.1f,%.1f] z[%.1f,%.1f]  w=%.1f d=%.1f" % (
                prim.GetName()[:42], mn[0] + UX, mx[0] + UX, mn[1] + UZ, mx[1] + UZ,
                mx[0] - mn[0], mx[1] - mn[1]))
