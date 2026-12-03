# -*- coding: utf-8 -*-
"""判断 Bing 中国影像的坐标基准：WGS84 还是 GCJ-02。
做法：OSM 建筑(WGS84) 分别按 WGS84 / GCJ-02 投到正射图，与影像里的真实建筑比对。
"""
import json, math, sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

LON0, LAT0 = 104.152, 35.9435
M_PER_DEG = 111320.0
COS_LAT0 = math.cos(math.radians(LAT0))
UX_OFF, UZ_OFF = 179.6, 541.75

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "r3_satellite"
GJ = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\lzu3d_repo\LZU-3D-Campus-main\delivery_pkg\兰大榆中_3D地图_Demo02\data\building_candidates.geojson")

meta = json.loads((OUT / "yuzhong_sat_meta.json").read_text(encoding="utf-8"))
X0, Z0, X1, Z1 = meta["world_x0"], meta["world_z0"], meta["world_x1"], meta["world_z1"]
W, H = meta["px_w"], meta["px_h"]

A = 6378245.0
EE = 0.00669342162296594323
PI = math.pi


def _tlat(x, y):
    r = -100.0 + 2.0*x + 3.0*y + 0.2*y*y + 0.1*x*y + 0.2*math.sqrt(abs(x))
    r += (20.0*math.sin(6.0*x*PI) + 20.0*math.sin(2.0*x*PI)) * 2.0/3.0
    r += (20.0*math.sin(y*PI) + 40.0*math.sin(y/3.0*PI)) * 2.0/3.0
    r += (160.0*math.sin(y/12.0*PI) + 320*math.sin(y*PI/30.0)) * 2.0/3.0
    return r


def _tlon(x, y):
    r = 300.0 + x + 2.0*y + 0.1*x*x + 0.1*x*y + 0.1*math.sqrt(abs(x))
    r += (20.0*math.sin(6.0*x*PI) + 20.0*math.sin(2.0*x*PI)) * 2.0/3.0
    r += (20.0*math.sin(x*PI) + 40.0*math.sin(x/3.0*PI)) * 2.0/3.0
    r += (150.0*math.sin(x/12.0*PI) + 300.0*math.sin(x/30.0*PI)) * 2.0/3.0
    return r


def wgs2gcj(lon, lat):
    dlat = _tlat(lon - 105.0, lat - 35.0)
    dlon = _tlon(lon - 105.0, lat - 35.0)
    rl = lat / 180.0 * PI
    m = math.sin(rl)
    m = 1 - EE*m*m
    sq = math.sqrt(m)
    dlat = (dlat * 180.0) / ((A * (1 - EE)) / (m * sq) * PI)
    dlon = (dlon * 180.0) / (A / sq * math.cos(rl) * PI)
    return lon + dlon, lat + dlat


def px(lon, lat):
    e = (lon - LON0) * M_PER_DEG * COS_LAT0
    n = (lat - LAT0) * M_PER_DEG
    x, z = e + UX_OFF, n + UZ_OFF
    u = (x - X0) / (X1 - X0) * W
    v = (1.0 - (z - Z0) / (Z1 - Z0)) * H
    return u, v


gj = json.loads(GJ.read_text(encoding="utf-8"))
feats = gj.get("features", [])
print("features", len(feats))

im0 = Image.open(OUT / "yuzhong_sat_z18.png").convert("RGB")
for tag, conv in (("wgs", lambda lo, la: (lo, la)), ("gcj", wgs2gcj)):
    im = im0.copy()
    d = ImageDraw.Draw(im)
    n = 0
    for f in feats:
        g = f.get("geometry") or {}
        ring = None
        if g.get("type") == "Polygon":
            ring = g["coordinates"][0]
        elif g.get("type") == "MultiPolygon":
            ring = g["coordinates"][0][0]
        if not ring or len(ring) < 3:
            continue
        pts = [px(*conv(lo, la)) for lo, la in ring]
        d.line(pts + [pts[0]], fill=(255, 40, 40), width=2)
        n += 1
    cu, cv = px(*conv(104.152 + 109.1/90128.0, 35.9435 - 546.35/111320.0))
    box = (int(cu-260), int(cv-260), int(cu+260), int(cv+260))
    crop = im.crop(box).resize((1040, 1040), Image.LANCZOS)
    crop.save(OUT / ("align_%s_tianshan.png" % tag))
    print(tag, "rings", n, "tianshan px", round(cu, 1), round(cv, 1))

# 偏移量
lo, la = 104.152 + 109.1/90128.0, 35.9435 - 546.35/111320.0
lo2, la2 = wgs2gcj(lo, la)
print("wgs->gcj delta m: de=%.1f dn=%.1f" % ((lo2-lo)*M_PER_DEG*COS_LAT0, (la2-la)*M_PER_DEG))
