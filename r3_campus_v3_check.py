"""阶段 B · 双校区 v3 几何核验（不依赖 Unity/Isaac；只读 GLB + metadata）.

做四件事：
1. 两份 v3 GLB 的 SHA 与 metadata `model_sha256` 对账；
2. 轴向/单位/缩放：确认 glTF +X 东/-Z 北/+Y 上、节点无 scale/rotation/matrix；
3. 每校区 ENU bbox 与「距世界原点最近的有名建筑」（机体在原点时相机能看到谁）；
4. **v3 榆中 vs v2 榆中**：同名 osm 节点的 translation 位移——判断差异是资源更新还是坐标错位。

输出：results/r3_campus_switch/verify/campus_v3_geometry.json
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parent
V3 = ROOT / "results" / "r3_campus_v3"
V2 = ROOT / "results" / "r3_frontend_threejs" / "assets" / "campus.glb"
OUT = ROOT / "results" / "r3_campus_switch" / "verify" / "campus_v3_geometry.json"

CAMPUSES = {
    "chengguan": {
        "glb": V3 / "models" / "lzu_chengguan_demo_v3.glb",
        "meta": V3 / "data" / "chengguan" / "scene_metadata.json",
    },
    "yuzhong": {
        "glb": V3 / "models" / "lzu_yuzhong_demo_v3.glb",
        "meta": V3 / "data" / "yuzhong" / "scene_metadata.json",
    },
}


def glb_json(path: Path) -> dict:
    b = path.read_bytes()
    off = 12
    while off < len(b):
        clen, ctype = struct.unpack_from("<II", b, off)
        off += 8
        if ctype == 0x4E4F534A:
            return json.loads(b[off:off + clen].decode("utf-8"))
        off += clen
    raise SystemExit("no JSON chunk: " + str(path))


def bbox_and_nodes(d: dict):
    acc = d["accessors"]
    mn = [1e30] * 3
    mx = [-1e30] * 3
    nodes = []
    n_scale = n_rot = n_matrix = 0
    for n in d["nodes"]:
        if "scale" in n:
            n_scale += 1
        if "rotation" in n:
            n_rot += 1
        if "matrix" in n:
            n_matrix += 1
        if "mesh" not in n or "name" not in n:
            continue
        t = n.get("translation", [0, 0, 0])
        for prim in d["meshes"][n["mesh"]]["primitives"]:
            a = acc[prim["attributes"]["POSITION"]]
            amn, amx = a.get("min"), a.get("max")
            if not amn or not amx:
                continue
            for k in range(3):
                mn[k] = min(mn[k], amn[k] + t[k])
                mx[k] = max(mx[k], amx[k] + t[k])
        nodes.append({
            "name": n["name"],
            "translation": [float(v) for v in t],
        })
    return mn, mx, nodes, {"nodes_with_scale": n_scale, "nodes_with_rotation": n_rot,
                           "nodes_with_matrix": n_matrix, "nodes": len(d["nodes"])}


def main() -> int:
    OUT.parent.mkdir(parents=True, exist_ok=True)
    res = {"task": "stage B dual-campus v3 geometry check", "campuses": {},
           "axis_convention": "+X east, +Y up, -Z north (meters); glTFast invert-X -> parent Y180 -> Unity (E,U,N)"}

    for key, paths in CAMPUSES.items():
        meta = json.loads(paths["meta"].read_text(encoding="utf-8"))
        glb_sha = hashlib.sha256(paths["glb"].read_bytes()).hexdigest()
        d = glb_json(paths["glb"])
        mn, mx, nodes, counts = bbox_and_nodes(d)
        enu_min = [mn[0], -mx[2], mn[1]]   # E=x, N=-z, U=y
        enu_max = [mx[0], -mn[2], mx[1]]
        # 距原点最近的有名建筑（机体在世界原点）
        named = []
        for n in nodes:
            if "osm" not in n["name"] and "terrain" not in n["name"]:
                continue
            t = n["translation"]
            enu = [t[0], -t[2], t[1]]
            named.append({"name": n["name"], "enu_m": enu,
                          "dist_to_origin_m": math.dist(enu, [0, 0, 0])})
        named.sort(key=lambda r: r["dist_to_origin_m"])
        res["campuses"][key] = {
            "glb": {"path": str(paths["glb"]), "bytes": paths["glb"].stat().st_size,
                    "sha256": glb_sha,
                    "metadata_model_sha256": meta.get("model_sha256"),
                    "sha_match": glb_sha.lower() == str(meta.get("model_sha256", "")).lower()},
            "metadata": {"campus_key": meta.get("campus_key"), "version": meta.get("version"),
                         "origin": meta.get("origin"), "view": meta.get("view"),
                         "entry": meta.get("entry"), "stats": meta.get("stats")},
            "node_flags": counts,
            "gltf_bbox": {"min": mn, "max": mx,
                          "size": [mx[i] - mn[i] for i in range(3)]},
            "enu_bbox": {"min": enu_min, "max": enu_max,
                         "size": [enu_max[0] - enu_min[0], enu_max[2] - enu_min[2],
                                  enu_max[1] - enu_min[1]]},
            "nearest_named": named[:6],
        }

    # v3 榆中 vs v2（同名 osm 节点 translation 位移）
    v2d = glb_json(V2)
    _, _, v2nodes, _ = bbox_and_nodes(v2d)
    v3nodes = res["campuses"]["yuzhong"]["_nodes_by_name"] = {}
    d3 = glb_json(CAMPUSES["yuzhong"]["glb"])
    for n in d3["nodes"]:
        if "mesh" in n and "name" in n and "osm" in n["name"]:
            v3nodes[n["name"]] = n.get("translation", [0, 0, 0])
    v2map = {n["name"]: n["translation"] for n in v2nodes if "osm" in n["name"]}
    common = sorted(set(v2map) & set(v3nodes))
    deltas = []
    for name in common:
        a = v2map[name]
        b = v3nodes[name]
        # 两侧都是 glTF 坐标，直接比 translation；ENU 位移 = (dx, -dz, dy)
        d_enu = [b[0] - a[0], -(b[2] - a[2]), b[1] - a[1]]
        deltas.append({"name": name, "delta_enu_m": d_enu,
                       "norm_m": math.sqrt(sum(v * v for v in d_enu))})
    deltas.sort(key=lambda r: -r["norm_m"])
    res["yuzhong_v3_vs_v2"] = {
        "v2_glb": str(V2), "v2_osm_nodes": len(v2map), "v3_osm_nodes": len(v3nodes),
        "common": len(common),
        "max_norm_m": deltas[0]["norm_m"] if deltas else None,
        "mean_norm_m": sum(r["norm_m"] for r in deltas) / len(deltas) if deltas else None,
        "worst": deltas[:8],
        "note": "同名 osm 节点位移；<1 m 视为资源更新（树/阴影/材质），>10 m 才是坐标错位",
    }
    del res["campuses"]["yuzhong"]["_nodes_by_name"]

    OUT.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    for k, c in res["campuses"].items():
        print(f"{k}: sha_match={c['glb']['sha_match']} nodes={c['node_flags']['nodes']} "
              f"scale={c['node_flags']['nodes_with_scale']} rot={c['node_flags']['nodes_with_rotation']} "
              f"enu_size={[round(v,1) for v in c['enu_bbox']['size']]} nearest={c['nearest_named'][0]['name'][:24] if c['nearest_named'] else None}")
    yc = res["yuzhong_v3_vs_v2"]
    print(f"yuzhong v3-vs-v2: common={yc['common']} max={yc['max_norm_m']:.3f} m mean={yc['mean_norm_m']:.3f} m")
    print(f"[v3] -> {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
