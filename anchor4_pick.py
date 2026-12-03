# -*- coding: utf-8 -*-
"""按同一相机把 USD 里所有建筑投影到像素，挑 4 个落在无遮挡安全区、且互相拉开距离的锚点。"""
import math
from pxr import Usd, UsdGeom

USD = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd"
EYE = (339.70, 59.80, 209.40)
LOOK = (305.19, 41.39, 117.37)
VFOV = 43.13
W, H = 1413, 816          # Isaac 视口
SAFE = (0, 1413, 0, 816)   # 先全画面，人工判断遮挡

stage = Usd.Stage.Open(USD)
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])


def n(a):
    m = math.sqrt(sum(v * v for v in a)); return tuple(v / m for v in a)


def sub(a, b): return tuple(a[i] - b[i] for i in range(3))
def dot(a, b): return sum(a[i] * b[i] for i in range(3))
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


fwd = n(sub(LOOK, EYE)); right = n(cross(fwd, (0, 1, 0))); up = cross(right, fwd)
ty = math.tan(math.radians(VFOV) / 2); tx = ty * (W / H)


def project(u):
    d = sub(u, EYE)
    x, y, z = dot(d, right), dot(d, up), dot(d, fwd)
    if z <= 0: return None
    return ((x / (z * tx) + 1) * 0.5 * W, (1 - (y / (z * ty) + 1) * 0.5 * H))


rows = []
for prim in stage.Traverse():
    if not prim.IsA(UsdGeom.Mesh):
        continue
    p = prim.GetPath().pathString
    if "/World/GLB/" not in p:
        continue
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    mn, mx = r.GetMin(), r.GetMax()
    sz = mx - mn
    if sz[0] * sz[1] < 2500:
        continue
    c = (mn + mx) * 0.5
    u = (c[0] + 179.6, c[2], c[1] + 541.75)      # USD -> Unity
    px = project(u)
    if px is None: continue
    if not (SAFE[0] <= px[0] <= SAFE[1] and SAFE[2] <= px[1] <= SAFE[3]):
        continue
    rows.append((px[0], px[1], prim.GetName(), u, sz))

rows.sort(key=lambda t: t[0])
print("safe-area buildings:", len(rows))
for x, y, name, u, sz in rows:
    print("px=(%6.1f,%6.1f)  %-32s unity=(%7.1f,%6.1f,%7.1f) w/d=%.0f/%.0f"
          % (x, y, name[:32], u[0], u[1], u[2], sz[0], sz[1]))
