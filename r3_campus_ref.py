"""阶段 B · 校园基准点：GLB 里已命名的楼 → three.js 图里的像素坐标（给 Coder 修导入变换后复核）.

背景：glTFast 4.x+ 的坐标转换是 **invert X**（包内 UpgradeGuides.md L192–204），
Unity 里校园会呈 180° 绕 Y 的样子；修法是给 Campus 父节点加 **绕 Y 180°**。
本脚本把几栋命名楼按 three.js 同机位投到像平面，给出「修好后应落在哪」的基准。

用法::
    python r3_campus_ref.py
    # 可选：把同样的期望点画到 Unity 截图上（修好后目视对比）
    python r3_campus_ref.py --unity-shot <unity.png>
"""

from __future__ import annotations

import argparse
import json
import math
import struct
from pathlib import Path

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent
VERIFY = ROOT / "results" / "r3_frontend_verify"
GLB = ROOT / "results" / "r3_frontend_threejs" / "assets" / "campus.glb"
SHOT = VERIFY / "threejs_seed1106_frame3284.png"
RESULT = VERIFY / "result.json"

# 选 4 栋在 three.js 图里分布均匀、可辨认的楼（名称子串 → 显示名）
REFS = [
    ("464554881", "教工宿舍33"),
    ("464554883", "教工宿舍34"),
    ("232146092", "学14"),
    ("802892579", "学生综合服务中心"),
]


def glb_json(path: Path) -> dict:
    b = path.read_bytes()
    off = 12
    while off < len(b):
        clen, ctype = struct.unpack_from("<II", b, off)
        off += 8
        if ctype == 0x4E4F534A:  # JSON
            return json.loads(b[off:off + clen].decode("utf-8"))
        off += clen
    raise SystemExit("no JSON chunk")


def project(P, eye, tgt, up, W, H, fov_deg):
    f = [tgt[i] - eye[i] for i in range(3)]
    n = math.sqrt(sum(v * v for v in f)); f = [v / n for v in f]
    r = [f[1] * up[2] - f[2] * up[1], f[2] * up[0] - f[0] * up[2], f[0] * up[1] - f[1] * up[0]]
    n = math.sqrt(sum(v * v for v in r)); r = [v / n for v in r]
    u = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]]
    d = [P[i] - eye[i] for i in range(3)]
    depth = sum(d[i] * f[i] for i in range(3))
    if depth <= 0:
        return None
    tan = math.tan(math.radians(fov_deg) / 2)
    nx = (sum(d[i] * r[i] for i in range(3)) / depth) / (tan * W / H)
    ny = (sum(d[i] * u[i] for i in range(3)) / depth) / tan
    return ((nx * .5 + .5) * W, (.5 - ny * .5) * H, depth)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--glb", default=str(GLB))
    ap.add_argument("--result", default=str(RESULT))
    ap.add_argument("--shot", default=str(SHOT))
    ap.add_argument("--unity-shot", default="")
    ap.add_argument("--out-json", default=str(VERIFY / "campus_reference.json"))
    ap.add_argument("--out-png", default=str(VERIFY / "campus_reference.png"))
    ap.add_argument("--out-unity-png", default=str(VERIFY / "campus_expected_on_unity.png"))
    args = ap.parse_args()

    d = glb_json(Path(args.glb))
    res = json.loads(Path(args.result).read_text(encoding="utf-8"))
    cam = res["camera"]
    W, H = res["screenshot"]["size_px"]
    eye = cam["eye_enu"]; tgt = cam["target_enu"]; fov = cam["fov_deg"]
    up = cam["up_enu"]
    acc = d["accessors"]

    refs = []
    for token, label in REFS:
        hit = None
        for n in d["nodes"]:
            if "mesh" not in n or "name" not in n or token not in n["name"]:
                continue
            a = acc[d["meshes"][n["mesh"]]["primitives"][0]["attributes"]["POSITION"]]
            mn, mx = a.get("min"), a.get("max")
            t = n.get("translation", [0, 0, 0])
            c = [(mn[k] + mx[k]) / 2 + t[k] for k in range(3)]
            enu = (c[0], -c[2], c[1])  # glTF(x,y,z) -> ENU(E,N,U) = (x, -z, y)
            px = project(enu, eye, tgt, up, W, H, fov)
            if px is None:
                continue
            # 基准点用「楼顶中心」：地面中心容易被前景树挡（实测 R1–R4 都落在树冠上）
            c_top = [c[0], mx[1] + t[1], c[2]]
            enu_top = (c_top[0], -c_top[2], c_top[1])
            px_top = project(enu_top, eye, tgt, up, W, H, fov)
            x_top, y_top, dep_top = px_top
            x, y, dep = px
            size = (mx[0] - mn[0], mx[1] - mn[1])
            hit = {
                "label": label,
                "glb_node": n["name"],
                "glb_translation": t,
                "enu_m": list(enu),
                "ground_px": [x, y],
                "enu_top_m": list(enu_top),
                "expected_px": [x_top, y_top],
                "depth_m": dep_top,
                "bbox_size_m": list(size),
                "expected_bbox_px": [size[0] / dep * (H / 2) / math.tan(math.radians(fov) / 2),
                                     size[1] / dep * (H / 2) / math.tan(math.radians(fov) / 2)],
                "note": "像素=楼顶中心（避免前景树遮挡）；修好 Campus 180° 后应落在这里",
            }
            break
        if hit:
            refs.append(hit)

    out = {
        "task": "stage B campus reference points (three.js frame 3284, same camera)",
        "camera": cam,
        "image": {"path": args.shot, "size": [W, H]},
        "fix": "glTFast 4.x+ 坐标转换 = invert X（包内 UpgradeGuides.md L192–204）→ Campus 父节点绕 Y 旋转 180°",
        "reference_points": refs,
    }
    Path(args.out_json).write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")

    # 画到 three.js 图
    img = Image.open(args.shot).convert("RGB")
    dr = ImageDraw.Draw(img)
    for i, r in enumerate(refs, 1):
        x, y = r["expected_px"]
        dr.ellipse([x - 7, y - 7, x + 7, y + 7], outline=(255, 0, 255), width=2)
        dr.line([x - 12, y, x + 12, y], fill=(255, 0, 255), width=1)
        dr.line([x, y - 12, x, y + 12], fill=(255, 0, 255), width=1)
        dr.text((x + 10, y - 18), f"R{i} {r['label']}", fill=(255, 0, 255))
    img.save(args.out_png)

    # 可选：同一组期望点画到 Unity 图上
    if args.unity_shot:
        u = Image.open(args.unity_shot).convert("RGB")
        du = ImageDraw.Draw(u)
        for i, r in enumerate(refs, 1):
            x, y = r["expected_px"]
            du.ellipse([x - 7, y - 7, x + 7, y + 7], outline=(0, 255, 255), width=2)
            du.text((x + 10, y - 18), f"expect R{i}", fill=(0, 255, 255))
        u.save(args.out_unity_png)

    # 2x2 放大标注：每栋楼裁 ±150×±80 px，放大 2 倍，十字=基准像素
    img0 = Image.open(args.shot).convert("RGB")
    cells = []
    for i, r in enumerate(refs, 1):
        x, y = r["expected_px"]
        cx, cy = int(round(x)), int(round(y))
        w, h = 300, 160
        x0 = max(0, min(img0.width - w, cx - w // 2))
        y0 = max(0, min(img0.height - h, cy - h // 2))
        c = img0.crop((x0, y0, x0 + w, y0 + h)).resize((600, 320), Image.LANCZOS)
        dc = ImageDraw.Draw(c)
        mx, my = (cx - x0) * 2, (cy - y0) * 2
        dc.line([(mx - 24, my), (mx + 24, my)], fill=(255, 0, 255), width=3)
        dc.line([(mx, my - 24), (mx, my + 24)], fill=(255, 0, 255), width=3)
        dc.ellipse([mx - 10, my - 10, mx + 10, my + 10], outline=(255, 0, 255), width=2)
        dc.rectangle([0, 0, 600, 30], fill=(0, 0, 0))
        dc.text((8, 8), "R%d %s  px=(%.1f,%.1f)  depth=%.0fm" % (i, r["label"], x, y, r["depth_m"]),
                fill=(255, 255, 255))
        cells.append(c)
    combo = Image.new("RGB", (1200, 680), (15, 15, 15))
    combo.paste(cells[0], (0, 20))
    combo.paste(cells[1], (600, 20))
    combo.paste(cells[2], (0, 340))
    combo.paste(cells[3], (600, 340))
    ImageDraw.Draw(combo).text((8, 4), "three.js frame 3284 - campus reference crops (crosshair = expected pixel)",
                               fill=(255, 255, 255))
    combo.save(VERIFY / "campus_reference_crops.png")

    # 同一组基准点裁 Unity 图（修好后十字应落在同一栋楼上）
    if args.unity_shot:
        img_u = Image.open(args.unity_shot).convert("RGB")
        cells_u = []
        for i, r in enumerate(refs, 1):
            x, y = r["expected_px"]
            cx, cy = int(round(x)), int(round(y))
            w, h = 300, 160
            x0 = max(0, min(img_u.width - w, cx - w // 2))
            y0 = max(0, min(img_u.height - h, cy - h // 2))
            c = img_u.crop((x0, y0, x0 + w, y0 + h)).resize((600, 320), Image.LANCZOS)
            dc = ImageDraw.Draw(c)
            mx, my = (cx - x0) * 2, (cy - y0) * 2
            dc.line([(mx - 24, my), (mx + 24, my)], fill=(0, 255, 255), width=3)
            dc.line([(mx, my - 24), (mx, my + 24)], fill=(0, 255, 255), width=3)
            dc.ellipse([mx - 10, my - 10, mx + 10, my + 10], outline=(0, 255, 255), width=2)
            dc.rectangle([0, 0, 300, 30], fill=(0, 0, 0))
            dc.text((8, 8), "R%d %s  expect=(%.1f,%.1f)" % (i, r["label"], x, y),
                    fill=(255, 255, 255))
            cells_u.append(c)
        combo_u = Image.new("RGB", (1200, 680), (15, 15, 15))
        combo_u.paste(cells_u[0], (0, 20))
        combo_u.paste(cells_u[1], (600, 20))
        combo_u.paste(cells_u[2], (0, 340))
        combo_u.paste(cells_u[3], (600, 340))
        ImageDraw.Draw(combo_u).text((8, 4), "Unity same camera - R1-R4 expected pixels (crosshair)",
                                     fill=(255, 255, 255))
        combo_u.save(VERIFY / "campus_reference_unity_crops.png")

    for i, r in enumerate(refs, 1):
        print(f"R{i} {r['label']:<12} ENU=({r['enu_m'][0]:8.2f},{r['enu_m'][1]:8.2f},{r['enu_m'][2]:5.2f}) "
              f"px=({r['expected_px'][0]:7.2f},{r['expected_px'][1]:6.2f}) depth={r['depth_m']:6.1f}m")
    print(f"[ref] -> {args.out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
