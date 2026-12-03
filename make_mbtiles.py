# -*- coding: utf-8 -*-
"""把已缓存的 Bing z18 瓦片打成本地离线瓦片包，给 Mission Planner / QGC 用。
产出：
  results/r3_satellite/yuzhong_z18.mbtiles   (SQLite, XYZ->TMS, jpeg)
  results/r3_satellite/mp_tiles/{z}/{x}/{y}.jpg  (Mission Planner 直接读的目录树)
瓦片源命名是 18_{tx}_{ty}.jpg（Google/Bing 的 XYZ，y 自北向南）。
"""
import json, shutil, sqlite3
from pathlib import Path
from PIL import Image

OUT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_satellite")
TILES = OUT / "tiles"
meta = json.loads((OUT / "yuzhong_sat_meta.json").read_text(encoding="utf-8"))
Z = meta["tiles"]["zoom"]
X0, X1 = meta["tiles"]["x"]
Y0, Y1 = meta["tiles"]["y"]
BBOX = meta["bbox_lonlat"]
W = (X1 - X0 + 1)
H = (Y1 - Y0 + 1)
N = 1 << Z

files = sorted(TILES.glob(f"{Z}_*.jpg"))
print("tiles on disk:", len(files))

# ---------- mbtiles ----------
mb = OUT / "yuzhong_z18.mbtiles"
if mb.exists():
    mb.unlink()
con = sqlite3.connect(str(mb))
cur = con.cursor()
cur.execute("CREATE TABLE metadata (name TEXT, value TEXT)")
cur.execute("CREATE TABLE tiles (zoom_level INTEGER, tile_column INTEGER, tile_row INTEGER, tile_data BLOB)")
cur.execute("CREATE UNIQUE INDEX tile_index ON tiles (zoom_level, tile_column, tile_row)")

m = {
    "name": "LZU Yuzhong campus (Bing Aerial z18, offline)",
    "format": "jpg",
    "type": "baselayer",
    "version": "1.0",
    "description": "Offline raster basemap for ArduPlane GCS. Bing Aerial tiles, ENU-referenced.",
    "attribution": "Imagery (c) Microsoft / Bing Maps (Aerial). For internal demo use only.",
    "minzoom": str(Z),
    "maxzoom": str(Z),
    "bounds": f"{min(BBOX[0][0], BBOX[1][0])},{min(BBOX[0][1], BBOX[1][1])},{max(BBOX[0][0], BBOX[1][0])},{max(BBOX[0][1], BBOX[1][1])}",
    "center": f"{(BBOX[0][0]+BBOX[1][0])/2},{(BBOX[0][1]+BBOX[1][1])/2},{Z}",
}
for k, v in m.items():
    cur.execute("INSERT INTO metadata VALUES (?,?)", (k, str(v)))

cnt = 0
for f in files:
    parts = f.stem.split("_")
    tx, ty = int(parts[1]), int(parts[2])
    tms_y = N - 1 - ty
    cur.execute("INSERT OR REPLACE INTO tiles VALUES (?,?,?,?)",
                (Z, tx, tms_y, f.read_bytes()))
    cnt += 1
con.commit()

# 缩略图（可选，MBTiles 规范里 0/0/0）
try:
    im = Image.open(OUT / "yuzhong_sat_aligned.png").convert("RGB")
    im.thumbnail((256, 256))
    im.save("thumb.jpg", "JPEG", quality=80)
    cur.execute("INSERT INTO tiles VALUES (?,?,?,?)", (0, 0, 0, Path("thumb.jpg").read_bytes()))
    Path("thumb.jpg").unlink()
    con.commit()
except Exception as e:
    print("thumb skip:", e)
con.close()
print(f"mbtiles {mb.name} {mb.stat().st_size/1e6:.1f} MB, {cnt} tiles")

# ---------- Mission Planner 目录树 ----------
mp = OUT / "mp_tiles"
if mp.exists():
    shutil.rmtree(mp)
cnt2 = 0
for f in files:
    parts = f.stem.split("_")
    tx, ty = int(parts[1]), int(parts[2])
    d = mp / str(Z) / str(tx)
    d.mkdir(parents=True, exist_ok=True)
    shutil.copy2(f, d / f"{ty}.jpg")
    cnt2 += 1
print(f"mp_tiles {cnt2} files under {mp}")

# 一份说明
readme = f"""# 兰州大学榆中校区离线瓦片包

## 内容
- `yuzhong_z18.mbtiles` — MBTiles（SQLite），z18，{cnt} 张 jpeg 瓦片，TMS 行号
- `mp_tiles/{Z}/{{x}}/{{y}}.jpg` — 裸目录树，XYZ 行号（Mission Planner 的 "Custom" 图层直接用）

## 覆盖范围
bbox (lon/lat): {m['bounds']}
约 3.6 km × 3.0 km，含校园本体与萃英山一侧。

## 用法
- **QGC**：把 `yuzhong_z18.mbtiles` 拷到 QGC 的离线地图目录（Windows:
  `%LOCALAPPDATA%\\QGCOffline\\` 或设置里 Map 页指定的 Offline Maps 目录），
  或在 QGC 设置 → Offline Maps → "Add" 选择该 .mbtiles，然后切到该图层。
- **Mission Planner**：配置 → 用户地图（User Maps）→ 源选 "Custom"，
  目录指向 `mp_tiles`，模板 `{{z}}/{{x}}/{{y}}.jpg`。

## 版权与配额
影像来自 Microsoft Bing Maps Aerial 瓦片，无 key 但不等于无授权：
公开发布/商用前必须走 Bing Maps 的企业授权；本包仅限内部演示与离线调试。
天地图影像（tianditu.gov.cn）需要 tk key，且有 QPS/日用量条款，未包含在本包内。
"""
(OUT / "TILE_PACK_README.md").write_text(readme, encoding="utf-8")
print("readme written")
