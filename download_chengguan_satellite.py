# -*- coding: utf-8 -*-
"""Bing z18 -> 兰州大学城关（盘旋路）校区 ENU 正射图。
无 GLB 资产，只做影像地面层；局部原点取校区中心，x=东 z=北，1 m/px。
"""
import json, math, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import urllib.request
import numpy as np
from PIL import Image

# 城关（盘旋路）校区中心 —— OSM way 464538785「兰州大学盘旋路校区」中心 36.047075/103.857166
LON0, LAT0 = 103.857166, 36.047075
M_PER_DEG = 111320.0
COS_LAT0 = math.cos(math.radians(LAT0))

ZOOM = 18
M_PER_PX = 1.0
# 输出范围（局部 ENU，米）
WX0, WX1 = -1500.0, 1500.0
WZ0, WZ1 = -1125.0, 1125.0

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = BASE / "results" / "r3_satellite"
CACHE = OUT / "tiles_chengguan"
CACHE.mkdir(parents=True, exist_ok=True)

PX_W = int(round((WX1 - WX0) / M_PER_PX))
PX_H = int(round((WZ1 - WZ0) / M_PER_PX))


def enu_to_lonlat(x, z):
    return LON0 + np.asarray(x) / (M_PER_DEG * COS_LAT0), LAT0 + np.asarray(z) / M_PER_DEG


def merc(lon, lat):
    x = (np.asarray(lon) + 180.0) / 360.0
    y = (1.0 - np.log(np.tan(np.radians(lat)) + 1.0 / np.cos(np.radians(lat))) / np.pi) / 2.0
    return x, y


def quadkey(tx, ty, z):
    q = []
    for i in range(z, 0, -1):
        d = 0
        m = 1 << (i - 1)
        if tx & m: d += 1
        if ty & m: d += 2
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
    lon_a, lat_a = enu_to_lonlat(WX0, WZ1)
    lon_b, lat_b = enu_to_lonlat(WX1, WZ0)
    n = 1 << ZOOM
    mx0, my0 = merc(lon_a, lat_a)
    mx1, my1 = merc(lon_b, lat_b)
    tx0, tx1 = int(mx0 * n), int(mx1 * n)
    ty0, ty1 = int(my0 * n), int(my1 * n)
    nx, ny = tx1 - tx0 + 1, ty1 - ty0 + 1
    print(f"tiles {nx}x{ny} = {nx*ny} @z{ZOOM}")

    jobs = [(tx, ty, ZOOM) for tx in range(tx0, tx1 + 1) for ty in range(ty0, ty1 + 1)]
    ok = fail = 0
    with ThreadPoolExecutor(max_workers=12) as ex:
        for p in ex.map(lambda a: fetch(*a), jobs):
            if p: ok += 1
            else: fail += 1
    print(f"download ok={ok} fail={fail}")

    mosaic = Image.new("RGB", (nx * 256, ny * 256), (0, 0, 0))
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            p = CACHE / f"{ZOOM}_{tx}_{ty}.jpg"
            if p.exists():
                mosaic.paste(Image.open(p).convert("RGB"), ((tx - tx0) * 256, (ty - ty0) * 256))
    mosaic.save(OUT / "mosaic_chengguan_z18.jpg", quality=92)

    xs = WX0 + (np.arange(PX_W) + 0.5) * M_PER_PX
    zs = WZ1 - (np.arange(PX_H) + 0.5) * M_PER_PX
    lon, _ = enu_to_lonlat(xs, np.zeros_like(xs))
    _, lat = enu_to_lonlat(np.zeros_like(zs), zs)
    mx, _ = merc(lon, lat)
    _, my = merc(lon, lat)
    col_px = (mx * n - tx0) * 256.0
    row_px = (my * n - ty0) * 256.0

    arr = np.asarray(mosaic).astype(np.float32)
    MH, MW = arr.shape[:2]
    c0 = np.clip(np.floor(col_px).astype(np.int32), 0, MW - 1)
    c1 = np.clip(c0 + 1, 0, MW - 1)
    cx = np.clip(col_px - c0, 0, 1)[:, None]
    r0 = np.clip(np.floor(row_px).astype(np.int32), 0, MH - 1)
    r1 = np.clip(r0 + 1, 0, MH - 1)
    ry = np.clip(row_px - r0, 0, 1)

    out = np.zeros((PX_H, PX_W, 3), dtype=np.float32)
    for i in range(PX_H):
        a = arr[int(r0[i])][c0] * (1 - cx) + arr[int(r0[i])][c1] * cx
        b = arr[int(r1[i])][c0] * (1 - cx) + arr[int(r1[i])][c1] * cx
        out[i] = a * (1 - ry[i]) + b * ry[i]

    img = Image.fromarray(np.clip(out, 0, 255).astype(np.uint8))
    img.save(OUT / "chengguan_sat_z18.png")
    print("ortho", img.size, (OUT / "chengguan_sat_z18.png").stat().st_size)

    meta = {
        "crs": "local ENU (equirectangular, center lon/lat = %.4f/%.4f)" % (LON0, LAT0),
        "world_x0": WX0, "world_z0": WZ0, "world_x1": WX1, "world_z1": WZ1,
        "meters_per_px": M_PER_PX, "px_w": PX_W, "px_h": PX_H,
        "uv_rule": {"u": "(x - x0)/(x1 - x0)", "v": "1 - (z - z0)/(z1 - z0)"},
        "src": "Bing Aerial tiles z18",
        "tiles": {"x": [tx0, tx1], "y": [ty0, ty1], "zoom": ZOOM, "ok": ok, "fail": fail},
    }
    (OUT / "chengguan_sat_meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(meta["tiles"], ensure_ascii=False))


if __name__ == "__main__":
    main()
