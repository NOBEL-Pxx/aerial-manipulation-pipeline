"""阶段 3 · GLB→USD 导入 + 尺度校准 + ENU 控制点 Umeyama 对齐（CPU-only）.

协议: results/r3_glb_enu/protocol.md（先于本脚本执行落盘）
输出: results/r3_glb_enu/{glb_yuzhong_zup.usda, result.json}
不启 Isaac Sim（避免与手动飞行面板抢 GPU）；不写回任何既有资产。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import struct
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------- 常量（冻结）
GLB_DEFAULT = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\lzu3d_repo\LZU-3D-Campus-main\lzu_yuzhong_demo_v2.glb")
GJ_DEFAULT = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\lzu3d_repo\LZU-3D-Campus-main\delivery_pkg\兰大榆中_3D地图_Demo02\data\building_candidates.geojson")
GEN_DEFAULT = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\lzu3d_repo\LZU-3D-Campus-main\delivery_pkg\兰大榆中_3D地图_Demo02\source\generate.py")
V3_USD_DEFAULT = Path(r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus\lzu_yuzhong_v3.usd")
OUT_DEFAULT = Path(__file__).resolve().parent / "results" / "r3_glb_enu"

ORIGIN_LON = 104.152
ORIGIN_LAT = 35.9435
M_PER_DEG = 111320.0
COS_LAT0 = math.cos(math.radians(ORIGIN_LAT))

# glTF(x_east, y_up, -z_north) -> USD(x_east, y_north, z_up)
R_GLTF2ZUP = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], dtype=np.float64)

BASE_Z_MAX = 0.6           # 底面点判定（USD z-up，m）
MIN_AREA_M2 = 1000.0       # 控制点候选最小足迹面积
K_CONTROL = 8              # 控制点数量（预注册）
GATE_RESIDUAL_M = 0.05     # 每点残差门限
GATE_SCALE_REL = 0.005     # |s-1|
GATE_YAW_DEG = 1.0
GATE_BBOX_M = 1e-3
GATE_DIM_ABS_M = 0.25
GATE_DIM_REL = 0.005

SCENE_NODE_COUNT_EXPECTED = 131
TRI_EXPECTED = 91527

# ---------------------------------------------------------------- 小工具


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_glb_raw(path: Path):
    raw = path.read_bytes()
    magic, version, total = struct.unpack_from("<III", raw, 0)
    if magic != 0x46546C67:
        raise ValueError("not a GLB file")
    if total != len(raw):
        raise ValueError(f"GLB length mismatch {total} vs {len(raw)}")
    off = 12
    js = None
    bin_chunk = b""
    chunks = []
    while off < total:
        clen, ctype = struct.unpack_from("<II", raw, off)
        off += 8
        payload = raw[off:off + clen]
        off += clen
        chunks.append({"type": hex(ctype), "len": clen})
        if ctype == 0x4E4F534A:
            js = json.loads(payload.decode("utf-8"))
        elif ctype == 0x004E4942:
            bin_chunk = payload
    if js is None:
        raise ValueError("no JSON chunk")
    return js, bin_chunk, {"version": version, "chunks": chunks}


_COMPONENT = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}


def accessor_array(js, bin_chunk, idx: int) -> np.ndarray:
    acc = js["accessors"][idx]
    n = int(acc["count"])
    ctype = acc["type"]
    comps = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}[ctype]
    dt = np.dtype(_COMPONENT[acc["componentType"]])
    if "bufferView" not in acc:
        return np.zeros((n, comps), dtype=dt)
    bv = js["bufferViews"][acc["bufferView"]]
    base = int(bv.get("byteOffset", 0)) + int(acc.get("byteOffset", 0))
    stride = int(bv.get("byteStride", 0)) or (comps * dt.itemsize)
    nbytes = stride * (n - 1) + comps * dt.itemsize
    buf = np.frombuffer(bin_chunk, dtype=np.uint8, count=nbytes, offset=base)
    arr = np.ndarray(shape=(n, comps), dtype=dt, buffer=buf, strides=(stride, dt.itemsize))
    out = np.array(arr, copy=True)
    if acc.get("normalized") and dt.kind in "ui":
        out = out.astype(np.float64) / float(np.iinfo(dt).max)
    return out


def hull_2d(points: np.ndarray) -> np.ndarray:
    """Andrew monotone chain；返回逆时针凸包顶点（不含重复首点）。"""
    pts = np.unique(np.round(np.asarray(points, dtype=np.float64), 9), axis=0)
    if len(pts) < 3:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def poly_area_centroid(poly: np.ndarray):
    x, y = poly[:, 0], poly[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cr = x * y1 - x1 * y
    a = float(cr.sum()) / 2.0
    if abs(a) < 1e-12:
        return poly.mean(axis=0), 0.0
    c = np.array([((x + x1) * cr).sum(), ((y + y1) * cr).sum()]) / (6.0 * a)
    return c, abs(a)


def umeyama_2d(x: np.ndarray, y: np.ndarray):
    """y ≈ s·R(θ)·x + t（2D 相似变换，Umeyama/Kabsch）。"""
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    n = x.shape[0]
    mu_x = x.mean(axis=0)
    mu_y = y.mean(axis=0)
    xc = x - mu_x
    yc = y - mu_y
    sigma = (yc.T @ xc) / n
    u, sv, vt = np.linalg.svd(sigma)
    d = np.eye(2)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        d[1, 1] = -1.0
    r = u @ d @ vt
    var_x = float((xc ** 2).sum() / n)
    s = float(np.trace(np.diag(sv) @ d) / var_x)
    t = mu_y - s * (r @ mu_x)
    pred = s * (x @ r.T) + t
    res = np.linalg.norm(y - pred, axis=1)
    theta = math.degrees(math.atan2(r[1, 0], r[0, 0]))
    return {"s": s, "theta_deg": theta, "R": r, "t": t, "residuals": res,
            "rms": float(np.sqrt((res ** 2).mean())), "max": float(res.max()),
            "pred": pred}


def bbox_dims(points_xz: np.ndarray):
    mn = points_xz.min(axis=0)
    mx = points_xz.max(axis=0)
    return mx - mn


# ---------------------------------------------------------------- GLB -> USD


def read_glb_nodes(js, bin_chunk):
    nodes = []
    for ni in range(len(js["nodes"])):
        node = js["nodes"][ni]
        mesh_idx = node.get("mesh")
        if mesh_idx is None:
            continue
        t = np.array(node.get("translation", [0.0, 0.0, 0.0]), dtype=np.float64)
        prims = js["meshes"][mesh_idx]["primitives"]
        verts, faces, colors, normals = [], [], [], []
        v_off = 0
        for prim in prims:
            if prim.get("mode", 4) != 4:
                raise ValueError(f"primitive mode {prim.get('mode')} unsupported (node {node.get('name')})")
            attrs = prim["attributes"]
            pos = accessor_array(js, bin_chunk, attrs["POSITION"]).astype(np.float64)
            idx = accessor_array(js, bin_chunk, prim["indices"]).reshape(-1).astype(np.int64) if "indices" in prim else np.arange(len(pos))
            verts.append(pos)
            faces.append(idx.reshape(-1, 3) + v_off)
            if "COLOR_0" in attrs:
                col = accessor_array(js, bin_chunk, attrs["COLOR_0"]).astype(np.float64)
                if col.shape[1] == 4:
                    col = col[:, :3]
                if col.max() > 1.5:
                    col = col / 255.0
                colors.append(col)
            else:
                colors.append(np.ones((len(pos), 3), dtype=np.float64))
            if "NORMAL" in attrs:
                nrm = accessor_array(js, bin_chunk, attrs["NORMAL"]).astype(np.float64)
                ln = np.linalg.norm(nrm, axis=1, keepdims=True)
                ln[ln == 0] = 1.0
                normals.append(nrm / ln)
            else:
                normals.append(np.zeros((len(pos), 3), dtype=np.float64))
            v_off += len(pos)
        nodes.append({
            "index": ni,
            "name": node.get("name", f"node_{ni}"),
            "translation": t,
            "points_gltf": np.concatenate(verts, axis=0),
            "faces": np.concatenate(faces, axis=0),
            "colors": np.concatenate(colors, axis=0),
            "normals": np.concatenate(normals, axis=0),
        })
    return nodes


def safe_prim_name(node: dict) -> str:
    tok = None
    m = re.search(r"osm_(\d+)", node["name"])
    if m:
        tok = "osm_" + m.group(1)
    else:
        m2 = re.match(r"([A-Za-z0-9_]+)", node["name"])
        tok = m2.group(1) if m2 else "node"
    return f"n{node['index']:03d}_{tok}"


def write_usd(nodes, out_path: Path):
    from pxr import Gf, Sdf, Usd, UsdGeom, Vt

    if out_path.exists():
        out_path.unlink()
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.Xform.Define(stage, "/World/Campus")

    tri_total = 0
    for node in nodes:
        pname = safe_prim_name(node)
        xf = UsdGeom.Xform.Define(stage, f"/World/Campus/{pname}")
        t_usd = R_GLTF2ZUP @ node["translation"]
        xf.AddTranslateOp().Set(Gf.Vec3d(float(t_usd[0]), float(t_usd[1]), float(t_usd[2])))
        xf.GetPrim().SetCustomData({"sourceName": node["name"].encode("utf-8").decode("utf-8"),
                                    "sourceNodeIndex": int(node["index"])})

        pts = (node["points_gltf"] @ R_GLTF2ZUP.T).astype(np.float32)
        mesh = UsdGeom.Mesh.Define(stage, f"/World/Campus/{pname}/mesh")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
        fvc = np.full(len(node["faces"]), 3, dtype=np.int32)
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(fvc))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(node["faces"].reshape(-1).astype(np.int32)))
        mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.stack([pts.min(axis=0), pts.max(axis=0)])))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        nrm = (node["normals"] @ R_GLTF2ZUP.T).astype(np.float32)
        if np.any(np.abs(nrm) > 0):
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(nrm))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        col = np.clip(node["colors"], 0.0, 1.0).astype(np.float32)
        pv = mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)
        pv.Set(Vt.Vec3fArray.FromNumpy(col))
        tri_total += len(node["faces"])

    stage.GetRootLayer().customLayerData = {
        "sourceGlb": str(GLB_DEFAULT),
        "glbSha256": sha256_file(GLB_DEFAULT),
        "axes": "+X east, +Y north, +Z up (converted from glTF +Y up / -Z north)",
        "units": "metres",
        "notes": "stage 3 GLB->USD smoke; materials via displayColor (COLOR_0); no render/asset change",
    }
    stage.Save()
    return tri_total


def verify_usd(usd_path: Path, nodes, expected_bbox: np.ndarray, expected_node_bbox: dict):
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(usd_path))
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    up_axis = UsdGeom.GetStageUpAxis(stage)
    default_prim = stage.GetDefaultPrim()
    mesh_count = 0
    tri_total = 0
    bad_fvc = 0
    missing = 0
    nonfinite = 0
    color_bad = 0
    node_bbox_err_max = 0.0
    pts_min = np.array([np.inf, np.inf, np.inf])
    pts_max = -np.array([np.inf, np.inf, np.inf])
    xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh_count += 1
        m = UsdGeom.Mesh(prim)
        pts = m.GetPointsAttr().Get()
        fvc = m.GetFaceVertexCountsAttr().Get()
        fvi = m.GetFaceVertexIndicesAttr().Get()
        if pts is None or fvc is None or fvi is None or len(pts) == 0 or len(fvi) == 0:
            missing += 1
            continue
        arr = np.array([[p[0], p[1], p[2]] for p in pts], dtype=np.float64)
        if not np.isfinite(arr).all():
            nonfinite += 1
        color = m.GetDisplayColorAttr().Get()
        if color is None or len(color) != len(pts):
            color_bad += 1
        fvc_arr = np.array(list(fvc), dtype=np.int64)
        if not np.all(fvc_arr == 3):
            bad_fvc += 1
        tri_total += int((fvc_arr == 3).sum())
        # 节点平移在父 Xform 上；Mesh 自身无 xformOp，故取父级世界矩阵
        mat = np.array(xf_cache.GetLocalToWorldTransform(prim.GetParent()), dtype=np.float64)
        pts_h = np.column_stack([arr, np.ones(len(arr))])
        # USD Gf 矩阵为行向量约定：p' = p * M（平移在第 4 行）
        world = (pts_h @ mat)[:, :3]
        pts_min = np.minimum(pts_min, world.min(axis=0))
        pts_max = np.maximum(pts_max, world.max(axis=0))
        exp = expected_node_bbox.get(prim.GetParent().GetName())
        if exp is not None:
            node_bbox_err_max = max(node_bbox_err_max,
                                    float(np.abs(np.concatenate([world.min(axis=0) - exp[0],
                                                                 world.max(axis=0) - exp[1]])).max()))
    root_layer = stage.GetRootLayer()
    external = [l.identifier for l in stage.GetUsedLayers()
                if l is not root_layer and not l.anonymous and l != stage.GetSessionLayer()]
    bbox_err = float(np.abs(np.concatenate([pts_min - expected_bbox[0], pts_max - expected_bbox[1]])).max())
    checks = {
        "meters_per_unit_1": bool(abs(meters - 1.0) < 1e-12),
        "up_axis_z": bool(up_axis == UsdGeom.Tokens.z),
        "default_prim": bool(default_prim and default_prim.IsValid()),
        "mesh_count_131": mesh_count == SCENE_NODE_COUNT_EXPECTED,
        "triangles_91527": tri_total == TRI_EXPECTED,
        "bbox_err_le_1e-3": bbox_err <= GATE_BBOX_M,
        "node_bbox_err_le_1e-3": node_bbox_err_max <= GATE_BBOX_M,
        "no_missing_arrays": missing == 0,
        "no_nonfinite": nonfinite == 0,
        "all_triangles": bad_fvc == 0,
        "display_color_per_vertex": color_bad == 0,
        "no_external_deps": len(external) == 0 and len(root_layer.subLayerPaths) == 0,
    }
    return {
        "checks": checks,
        "meters_per_unit": float(meters),
        "up_axis": str(up_axis),
        "mesh_count": mesh_count,
        "triangles": tri_total,
        "bbox_min": pts_min.tolist(),
        "bbox_max": pts_max.tolist(),
        "bbox_err_m": bbox_err,
        "node_bbox_err_m": node_bbox_err_max,
        "used_layers": [l.identifier for l in stage.GetUsedLayers()],
        "external_layers": external,
        "usd_sha256": sha256_file(usd_path),
        "usd_bytes": usd_path.stat().st_size,
    }


# ---------------------------------------------------------------- 控制点


def enu_from_lonlat(lon: np.ndarray, lat: np.ndarray):
    return np.column_stack([(lon - ORIGIN_LON) * M_PER_DEG * COS_LAT0,
                            (lat - ORIGIN_LAT) * M_PER_DEG])


def load_geojson(path: Path):
    gj = json.loads(path.read_text(encoding="utf-8"))
    out = {}
    for f in gj["features"]:
        ring = np.array(f["geometry"]["coordinates"][0][:-1], dtype=np.float64)
        out[int(f["properties"]["osm_id"])] = {
            "name": f["properties"].get("name"),
            "lonlat": ring,
            "area_deg2": 0.0,
        }
    return out


def collect_control_candidates(nodes, geojson, usd_points_by_node):
    cand = []
    for node in nodes:
        m = re.search(r"osm_(\d+)", node["name"])
        if not m:
            continue
        pid = int(m.group(1))
        if pid not in geojson:
            continue
        pts_usd = usd_points_by_node[safe_prim_name(node)]
        base = pts_usd[pts_usd[:, 2] < BASE_Z_MAX][:, :2]
        if len(base) < 3:
            continue
        hull = hull_2d(base)
        c_usd, area_usd = poly_area_centroid(hull)
        ll = geojson[pid]["lonlat"]
        enu = enu_from_lonlat(ll[:, 0], ll[:, 1])
        hull_enu = hull_2d(enu)
        c_enu, area_enu = poly_area_centroid(hull_enu)
        cand.append({
            "osm_id": pid,
            "name": geojson[pid]["name"],
            "area_m2": float(area_enu),
            "area_usd_m2": float(area_usd),
            "enu": c_enu,
            "usd": c_usd,
            "poly_enu": hull_enu,
            "base_usd": base,
        })
    cand.sort(key=lambda c: c["osm_id"])
    return [c for c in cand if c["area_m2"] >= MIN_AREA_M2]


def select_control_points(cand, k=K_CONTROL):
    pool = list(cand)
    if len(pool) <= k:
        return pool
    chosen = [min(pool, key=lambda c: c["osm_id"])]
    pool = [c for c in pool if c is not chosen[0]]
    while len(chosen) < k and pool:
        best = None
        best_d = -1.0
        for c in pool:
            d = min(np.linalg.norm(c["enu"] - q["enu"]) for q in chosen)
            if d > best_d:
                best_d = d
                best = c
        chosen.append(best)
        pool.remove(best)
    return chosen


def noncollinear_metrics(pts: np.ndarray):
    hull = hull_2d(pts)
    _, area = poly_area_centroid(hull) if len(hull) >= 3 else (None, 0.0)
    cov = np.cov((pts - pts.mean(axis=0)).T)
    ev = np.linalg.eigvalsh(cov)
    ratio = float(ev.min() / ev.max()) if ev.max() > 0 else 0.0
    return {"hull_area_m2": float(area), "eig_min_over_max": ratio,
            "pass": bool(area >= 1e5 and ratio >= 0.01)}


# ---------------------------------------------------------------- WGS84 椭球 ENU（次级）


def ellipsoidal_enu(lon: np.ndarray, lat: np.ndarray):
    a = 6378137.0
    f = 1.0 / 298.257223563
    e2 = f * (2 - f)
    phi0 = math.radians(ORIGIN_LAT)
    lam0 = math.radians(ORIGIN_LON)
    den = 1.0 - e2 * math.sin(phi0) ** 2
    n0 = a / math.sqrt(den)
    m0 = a * (1.0 - e2) / den ** 1.5
    dlat = np.radians(lat - ORIGIN_LAT)
    dlon = np.radians(lon - ORIGIN_LON)
    phi = np.radians(lat)
    n = a / np.sqrt(1.0 - e2 * np.sin(phi) ** 2)
    east = n * np.cos(phi) * dlon
    north = m0 * dlat
    return np.column_stack([east, north])


# ---------------------------------------------------------------- main


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--glb", default=str(GLB_DEFAULT))
    ap.add_argument("--geojson", default=str(GJ_DEFAULT))
    ap.add_argument("--out", default=str(OUT_DEFAULT))
    ap.add_argument("--usd-name", default="glb_yuzhong_zup.usda")
    args = ap.parse_args()

    t0 = time.time()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    res_path = out_dir / "result.json"
    if res_path.exists():
        raise SystemExit(f"refuse overwrite: {res_path} exists (new dir per experiment)")

    glb = Path(args.glb)
    gpath = Path(args.geojson)
    usd_path = out_dir / args.usd_name

    print("[1/6] parse GLB", flush=True)
    js, bin_chunk, glb_meta = load_glb_raw(glb)
    nodes = read_glb_nodes(js, bin_chunk)
    tri_src = int(sum(len(n["faces"]) for n in nodes))
    print(f"      nodes={len(nodes)} triangles={tri_src}", flush=True)
    extras = js.get("scenes", [{}])[0].get("extras") or {}
    gltf_asset = js.get("asset", {})

    # world points (gltf -> z-up), expected bbox（另存每节点期望 bbox，用于逐节点核对节点平移）
    all_world = []
    expected_node_bbox = {}
    for node in nodes:
        p = (node["points_gltf"] + node["translation"]) @ R_GLTF2ZUP.T
        all_world.append(p)
        expected_node_bbox[safe_prim_name(node)] = (p.min(axis=0), p.max(axis=0))
    all_world = np.concatenate(all_world, axis=0)
    expected_bbox = np.stack([all_world.min(axis=0), all_world.max(axis=0)])

    from pxr import Usd as _Usd
    usd_version = ".".join(str(v) for v in _Usd.GetVersion())
    print("[2/6] write USD", flush=True)
    write_usd(nodes, usd_path)
    print(f"      wrote {usd_path.name} {usd_path.stat().st_size} B", flush=True)

    print("[3/6] verify USD (reopen)", flush=True)
    usd_info = verify_usd(usd_path, nodes, expected_bbox, expected_node_bbox)
    print("      checks", json.dumps(usd_info["checks"], ensure_ascii=False), flush=True)

    # reload USD world points per node for control points (from the written asset)
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.Open(str(usd_path))
    usd_points_by_node = {}
    xf_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mat = np.array(xf_cache.GetLocalToWorldTransform(prim.GetParent()), dtype=np.float64)
        pts = np.array([[p[0], p[1], p[2]] for p in UsdGeom.Mesh(prim).GetPointsAttr().Get()], dtype=np.float64)
        # USD Gf 矩阵为行向量约定：p' = p * M
        world = (np.column_stack([pts, np.ones(len(pts))]) @ mat)[:, :3]
        parent = prim.GetParent().GetName()
        usd_points_by_node[parent] = world

    print("[4/6] control points + Umeyama", flush=True)
    geojson = load_geojson(gpath)
    cand = collect_control_candidates(nodes, geojson, usd_points_by_node)
    chosen = select_control_points(cand, K_CONTROL)
    x = np.array([c["usd"] for c in chosen])
    y = np.array([c["enu"] for c in chosen])
    fit = umeyama_2d(x, y)
    nc = noncollinear_metrics(y)

    cps = []
    for i, c in enumerate(chosen):
        cps.append({
            "osm_id": c["osm_id"], "name": c["name"],
            "area_m2": round(c["area_m2"], 2),
            "usd_xy": [round(float(v), 4) for v in c["usd"]],
            "enu_xy": [round(float(v), 4) for v in c["enu"]],
            "residual_m": round(float(fit["residuals"][i]), 6),
        })

    # known-dimension scale check on 3 largest control buildings
    dims = []
    for c in sorted(chosen, key=lambda q: -q["area_m2"])[:3]:
        d_enu = bbox_dims(c["poly_enu"])
        d_usd = bbox_dims(hull_2d(c["base_usd"]))
        for axis, a_enu, a_usd in (("dx", d_enu[0], d_usd[0]), ("dy", d_enu[1], d_usd[1])):
            err = float(a_usd - a_enu)
            rel = float(abs(err) / a_enu) if a_enu > 0 else float("inf")
            dims.append({"osm_id": c["osm_id"], "name": c["name"], "axis": axis,
                         "enu_m": round(float(a_enu), 4), "usd_m": round(float(a_usd), 4),
                         "abs_err_m": round(err, 6), "rel_err": round(rel, 8),
                         "pass": bool(abs(err) <= GATE_DIM_ABS_M and rel <= GATE_DIM_REL)})
    dims_pass = bool(all(d["pass"] for d in dims))

    print("[5/6] ellipsoidal check (report only)", flush=True)
    # 同一组 OSM 顶点分别投到「交付地图 ENU」与「WGS84 椭球局部 ENU」，再做 Umeyama：
    # 两侧用的是同一批 lon/lat 顶点，残差只反映投影模型差异（不掺质心定义差）。
    verts_ll = np.concatenate([geojson[c["osm_id"]]["lonlat"] for c in chosen], axis=0)
    y_map = enu_from_lonlat(verts_ll[:, 0], verts_ll[:, 1])
    y_ell = ellipsoidal_enu(verts_ll[:, 0], verts_ll[:, 1])
    fit_ell = umeyama_2d(y_map, y_ell)
    a = 6378137.0
    f = 1.0 / 298.257223563
    e2 = f * (2 - f)
    phi0 = math.radians(ORIGIN_LAT)
    den0 = 1.0 - e2 * math.sin(phi0) ** 2
    n0 = a / math.sqrt(den0)
    m0 = a * (1.0 - e2) / den0 ** 1.5
    k_east = n0 * math.pi / 180.0 / M_PER_DEG
    k_north = m0 * math.pi / 180.0 / M_PER_DEG

    print("[6/6] decision + result.json", flush=True)
    import_pass = bool(all(usd_info["checks"].values()))
    enu_pass = bool(fit["max"] <= GATE_RESIDUAL_M and fit["rms"] <= GATE_RESIDUAL_M
                    and abs(fit["s"] - 1.0) <= GATE_SCALE_REL
                    and abs(fit["theta_deg"]) <= GATE_YAW_DEG and nc["pass"])
    decision = {
        "import_pass": import_pass,
        "scale_pass": dims_pass,
        "enu_alignment_pass": enu_pass,
        "all_pass": bool(import_pass and dims_pass and enu_pass),
        "gates": {
            "residual_max_m": GATE_RESIDUAL_M,
            "residual_rms_m": GATE_RESIDUAL_M,
            "scale_rel": GATE_SCALE_REL,
            "yaw_deg": GATE_YAW_DEG,
            "dim_abs_m": GATE_DIM_ABS_M,
            "dim_rel": GATE_DIM_REL,
            "noncollinear_hull_area_m2": 1e5,
            "noncollinear_eig_ratio": 0.01,
        },
        "reason": [],
    }
    if not import_pass:
        decision["reason"].append("USD import checks failed: " + ",".join(k for k, v in usd_info["checks"].items() if not v))
    if not dims_pass:
        decision["reason"].append("dimension check failed: " + ",".join(f"{d['osm_id']}/{d['axis']}" for d in dims if not d["pass"]))
    if not enu_pass:
        decision["reason"].append(f"enu fit out of gate: max={fit['max']:.4f} rms={fit['rms']:.4f} s={fit['s']:.6f} yaw={fit['theta_deg']:.4f}")

    result = {
        "task": "stage3 GLB->USD import smoke + scale calibration + ENU Umeyama alignment",
        "protocol": "results/r3_glb_enu/protocol.md",
        "run_id": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "elapsed_s": round(time.time() - t0, 2),
        "inputs": {
            "glb": {"path": str(glb), "sha256": sha256_file(glb), "bytes": glb.stat().st_size},
            "geojson": {"path": str(gpath), "sha256": sha256_file(gpath), "bytes": gpath.stat().st_size},
            "generate_py": {"path": str(GEN_DEFAULT), "sha256": sha256_file(GEN_DEFAULT), "bytes": GEN_DEFAULT.stat().st_size},
            "v3_usd": {"path": str(V3_USD_DEFAULT), "sha256": sha256_file(V3_USD_DEFAULT), "bytes": V3_USD_DEFAULT.stat().st_size},
            "protocol": {"path": "results/r3_glb_enu/protocol.md",
                         "sha256": sha256_file(Path(__file__).resolve().parent / "results" / "r3_glb_enu" / "protocol.md")},
            "script": {"path": "r3_glb_enu.py", "sha256": sha256_file(Path(__file__).resolve())},
        },
        "env": {
            "python": sys.version.split()[0],
            "numpy": np.__version__,
            "usd": usd_version,
        },
        "glb": {
            "asset": gltf_asset,
            "scene_extras": extras,
            "chunks": glb_meta["chunks"],
            "nodes": len(nodes),
            "triangles": tri_src,
            "bbox_gltf": [expected_bbox[0].tolist(), expected_bbox[1].tolist()],
            "bbox_gltf_up_axis": "Z (after conversion; source glTF is Y-up)",
        },
        "usd": usd_info,
        "scale_check": {"buildings": dims, "pass": dims_pass},
        "control_points": cps,
        "fit": {
            "scale": fit["s"],
            "yaw_deg": fit["theta_deg"],
            "R": fit["R"].tolist(),
            "t": fit["t"].tolist(),
            "rms_m": fit["rms"],
            "max_m": fit["max"],
            "residuals_m": [float(v) for v in fit["residuals"]],
            "noncollinear": nc,
        },
        "geodetic_check": {
            "note": "同一批 OSM 顶点，交付地图 ENU（111320 等距圆柱）vs WGS84 椭球局部 ENU；只报告，不作门",
            "n_vertices": int(len(verts_ll)),
            "scale": fit_ell["s"],
            "yaw_deg": fit_ell["theta_deg"],
            "t": fit_ell["t"].tolist(),
            "rms_m": fit_ell["rms"],
            "max_m": fit_ell["max"],
            "residuals_m": [float(v) for v in fit_ell["residuals"]],
            "analytic_scale_map_vs_wgs84": {"east": k_east, "north": k_north},
        },
        "decision": decision,
        "honesty": "控制点两侧同源 OSM（GLB 由该数据程序化生成），验的是轴变换/米制/投影转换一致性，不是 OSM 测绘精度；高度为估计值，本块不评。",
    }
    res_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"all_pass": decision["all_pass"], "import": import_pass, "scale": dims_pass, "enu": enu_pass,
                      "rms_m": round(fit["rms"], 5), "max_m": round(fit["max"], 5),
                      "s": round(fit["s"], 6), "yaw_deg": round(fit["theta_deg"], 4)}, ensure_ascii=False), flush=True)
    print(f"done in {time.time() - t0:.1f}s -> {res_path}", flush=True)


if __name__ == "__main__":
    main()
