# -*- coding: utf-8 -*-
"""Bing 卫星瓦片 -> ENU 对齐正射图（兰大榆中校区）。

坐标事实（来自 results/r3_glb_enu/result.json）：
  fit.scale = 1.0000000002, fit.yaw_deg = -1.2e-9, t ≈ 0
  => USD 世界 (x, y) 就是交付地图 ENU（等距圆柱近似）
     east  = (lon - 104.152) * 111320 * cos(35.9435)
     north = (lat - 35.9435) * 111320
Unity 世界坐标： Unity_x = USD_x + 179.6, Unity_z = USD_y + 541.75

输出：
  yuzhong_sat_z18.png   按 Unity 世界 x/z 对齐的正射图（1 m/px）
  yuzhong_sat_meta.json  世界范围 / 分辨率 / 反算公式
"""
import json, math, os, sys, io, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import urllib.request
import numpy as np
from PIL import Image

LON0, LAT0 = 104.152, 35.9435
M_PER_DEG = 111320.0
COS_LAT0 = math.cos(math.radians(LAT0))
UX_OFF, UZ_OFF = 179.6, 541.75        # Unity = USD + offset

ZOOM = 18
OUT_M_PER_PX = 1.0

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "r3_satellite"
CACHE = OUT / "tiles"
OUT.mkdir(parents=True, exist_ok=True)
CACHE.mkdir(parents=True, exist_ok=True)

# 瓦片/马赛克覆盖范围（要能容纳平移校正后的采样域）
MX0, MX1 = -1600.0, 2150.0
MZ0, MZ1 = -1950.0, 850.0
# 输出正射图范围（校园 + 余量）
WX0, WX1 = -1520.0, 1140.0
WZ0, WZ1 = -900.0, 800.0
W_M, H_M = WX1 - WX0, WZ1 - WZ0
PX_W = int(round(W_M / OUT_M_PER_PX))
PX_H = int(round(H_M / OUT_M_PER_PX))


def enu_to_lonlat(x, z):
    """Unity 世界 (x,z) -> 经纬度"""
    usd_x, usd_y = x - UX_OFF, z - UZ_OFF
    lon = LON0 + usd_x / (M_PER_DEG * COS_LAT0)
    lat = LAT0 + usd_y / M_PER_DEG
    return lon, lat


def merc(lon, lat):
    x = (np.asarray(lon) + 180.0) / 360.0
    y = (1.0 - np.log(np.tan(np.radians(lat)) + 1.0 / np.cos(np.radians(lat))) / np.pi) / 2.0
    return x, y


def quadkey(tx, ty, z):
    q = []
    for i in range(z, 0, -1):
        d = 0
        m = 1 << (i - 1)
        if (tx & m):
            d += 1
        if (ty & m):
            d += 2
        q.append(str(d))
    return "".join(q)


def fetch(tx, ty, z):
    p = CACHE / f"{z}_{tx}_{ty}.jpg"
    if p.exists() and p.stat().st_size > 2000:
        return p
    qk = quadkey(tx, ty, z)
    url = f"https://ecn.t0.tiles.virtualearth.net/tiles/a{qk}.jpeg?g=1"
    req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
    for k in range(3):
        try:
            with urllib.request.urlopen(req, timeout=25) as r:
                data = r.read()
            if len(data) > 2000:
                p.write_bytes(data)
                return p
        except Exception:
            time.sleep(0.4 * (k + 1))
    return None


def main():
    lon_a, lat_a = enu_to_lonlat(MX0, MZ1)   # 左上 = 西、北
    lon_b, lat_b = enu_to_lonlat(MX1, MZ0)   # 右下 = 东、南
    n = 1 << ZOOM
    mx0, my0 = merc(lon_a, lat_a)
    mx1, my1 = merc(lon_b, lat_b)
    tx0, tx1 = int(mx0 * n), int(mx1 * n)
    ty0, ty1 = int(my0 * n), int(my1 * n)
    nx, ny = tx1 - tx0 + 1, ty1 - ty0 + 1
    print(f"tiles {nx}x{ny} = {nx*ny} @z{ZOOM}  lon[{lon_a:.5f},{lon_b:.5f}] lat[{lat_a:.5f},{lat_b:.5f}]")

    jobs = [(tx, ty, ZOOM) for tx in range(tx0, tx1 + 1) for ty in range(ty0, ty1 + 1)]
    ok, fail = 0, 0
    with ThreadPoolExecutor(max_workers=12) as ex:
        for p in ex.map(lambda a: fetch(*a), jobs):
            if p: ok += 1
            else: fail += 1
    print(f"download ok={ok} fail={fail}")

    mosaic = Image.new("RGB", (nx * 256, ny * 256), (0, 0, 0))
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            p = CACHE / f"{ZOOM}_{tx}_{ty}.jpg"
            if not p.exists():
                continue
            im = Image.open(p).convert("RGB")
            mosaic.paste(im, ((tx - tx0) * 256, (ty - ty0) * 256))
    mosaic.save(OUT / f"mosaic_z{ZOOM}.jpg", quality=92)
    print("mosaic", mosaic.size)

    # 目标像素 -> 经纬度 -> mercator 像素坐标（分离轴：x 只依赖 lon，y 只依赖 lat）
    xs = WX0 + (np.arange(PX_W) + 0.5) * OUT_M_PER_PX
    zs = WZ1 - (np.arange(PX_H) + 0.5) * OUT_M_PER_PX   # 图片第 0 行 = 世界 z 最大
    lon, _ = enu_to_lonlat(xs, np.full_like(xs, WZ0))
    _, lat = enu_to_lonlat(np.full_like(zs, WX0), zs)
    mx, _ = merc(lon, lat)
    _, my = merc(lon, lat)
    col = mx * n - tx0            # tile 列坐标（单位 tile）
    row = my * n - ty0
    col_px = col * 256.0
    row_px = row * 256.0

    arr = np.asarray(mosaic).astype(np.float32)
    MX_H, MX_W = arr.shape[:2]

    # 双线性：先按行插值（x 方向），再按列
    c0 = np.clip(np.floor(col_px).astype(np.int32), 0, MX_W - 1)
    c1 = np.clip(c0 + 1, 0, MX_W - 1)
    cx = np.clip(col_px - c0, 0, 1)[:, None]
    row_lo = np.clip(row_px.astype(np.int32), 0, MX_H - 1)
    row_hi = np.clip(row_px.astype(np.int32) + 1, 0, MX_H - 1)
    ry = np.clip(row_px - np.floor(row_px), 0, 1)

    out = np.zeros((PX_H, PX_W, 3), dtype=np.float32)
    for r_out in range(PX_H):
        r_lo, r_hi = int(row_lo[r_out]), int(row_hi[r_out])
        a = arr[r_lo][c0] * (1 - cx) + arr[r_lo][c1] * cx
        b = arr[r_hi][c0] * (1 - cx) + arr[r_hi][c1] * cx
        k = float(ry[r_out])
        out[r_out] = a * (1 - k) + b * k

    img = Image.fromarray(np.clip(out, 0, 255).astype(np.uint8))
    dst = OUT / "yuzhong_sat_z18.png"
    img.save(dst)
    print("ortho", img.size, dst.stat().st_size, "B")

    meta = {
        "crs": "ENU (equirectangular, origin lon/lat = %.4f/%.4f)" % (LON0, LAT0),
        "note": "USD world (x,y) == ENU east/north (fit.scale=1, yaw=0); Unity = USD + (179.6, 541.75)",
        "world_x0": WX0, "world_z0": WZ0, "world_x1": WX1, "world_z1": WZ1,
        "meters_per_px": OUT_M_PER_PX, "px_w": PX_W, "px_h": PX_H,
        "uv_rule": {
            "u": "(world.x - world_x0) / (world_x1 - world_x0)",
            "v": "1 - (world.z - world_z0) / (world_z1 - world_z0)",
        },
        "src": "Bing Aerial tiles z%d, quadkey ecn.t0.tiles.virtualearth.net" % ZOOM,
        "tiles": {"x": [tx0, tx1], "y": [ty0, ty1], "zoom": ZOOM, "ok": ok, "fail": fail},
        "bbox_lonlat": [[lon_a, lat_a], [lon_b, lat_b]],
    }
    (OUT / "yuzhong_sat_meta.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(meta, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
