"""阶段 B · 两侧同帧位置差（预注册口径：换算回 ENU 公共系，逐物体每轴 Δ + 模长 ≤1 mm）.

输入：
- 回放源 `results/r3_pair_consistency/udp_side.jsonl`（seed 1106，已证与 Isaac 真值逐位一致）；
- three.js 侧 `results/r3_frontend_verify/result.json`（同帧截图 + 像素重投影）；
- Unity 侧 `r3_compare_probe.json`（`R3CompareProbe.cs` 落盘的世界坐标/相机参数）。

输出：`results/r3_frontend_verify/result_pair.json`。
Unity 未就绪时仍落盘 `unity_pending` 状态（不伪造数字，exit 2）。

用法::
    python r3_frontend_diff.py --frame 3284
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent
VERIFY = ROOT / "results" / "r3_frontend_verify"


def load_json(p: Path):
    return json.loads(p.read_text(encoding="utf-8"))


def red_centroid(png: Path, near_px=None):
    """在截图里找红色小块（payload #EF3D2A / Unity 红材质），返回离 near_px 最近的连通块。"""
    if not png.exists():
        return None
    arr = np.asarray(Image.open(png).convert("RGB")).astype(np.int16)
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    mask = (r > 90) & (r > 1.5 * g) & (r > 1.5 * b)
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    seen = np.zeros(mask.shape, dtype=bool)
    found = []
    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if seen[y0, x0]:
            continue
        stack = [(y0, x0)]
        seen[y0, x0] = True
        pts = []
        while stack:
            y, x = stack.pop()
            pts.append((x, y))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < mask.shape[0] and 0 <= xx < mask.shape[1] \
                            and mask[yy, xx] and not seen[yy, xx]:
                        seen[yy, xx] = True
                        stack.append((yy, xx))
        if len(pts) >= 3:
            a = np.array(pts, dtype=float)
            found.append({"n_px": len(pts), "centroid_px": [float(a[:, 0].mean()), float(a[:, 1].mean())]})
    if not found:
        return None
    if near_px is None:
        return max(found, key=lambda d: d["n_px"])
    best = min(found, key=lambda d: math.dist(d["centroid_px"], near_px))
    best["dist_to_expected_px"] = math.dist(best["centroid_px"], near_px)
    return best


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", type=int, default=3284)
    ap.add_argument("--src", default=str(ROOT / "results" / "r3_pair_consistency" / "udp_side.jsonl"))
    ap.add_argument("--three", default=str(VERIFY / "result.json"))
    ap.add_argument("--unity-json", default=str(VERIFY / "unity_out" / "r3_compare_probe.json"))
    ap.add_argument("--out", default=str(VERIFY / "result_pair.json"))
    args = ap.parse_args()

    out = Path(args.out)
    src = Path(args.src)
    rows = [json.loads(l) for l in src.read_text(encoding="utf-8").splitlines() if l.strip()]
    by_frame = {int(r.get("frame", -1)): r for r in rows}
    if args.frame not in by_frame:
        raise SystemExit(f"frame {args.frame} 不在 {src}")
    state = by_frame[args.frame]
    src_drone = state["drone"]["pos"]
    src_payload = state["objects"]["payload"]["pos"]

    three = load_json(Path(args.three))
    three_ok = int(three.get("source", {}).get("frame", -1)) == args.frame

    res = {
        "task": "stage B Unity vs three.js same-seed same-camera position difference (ENU common frame)",
        "frame": args.frame,
        "source": {"jsonl": str(src), "drone_enu": src_drone, "payload_enu": src_payload},
        "prereg": {
            "frame_pairing": "同一 frame/seq，禁止跨帧",
            "common_frame": "ENU；Unity 逆映射 (E,N,U)=(x,z,y)，three 逆映射 (E,N,U)=(x,−z,y)",
            "gate_mm": 1.0,
            "pixel_gate_px": 3.0,
        },
        "threejs": {
            "result_json": str(args.three),
            "frame_ok": three_ok,
            "payload_expected_px": three.get("objects", {}).get("payload", {}).get("expected_px"),
            "payload_measured_px": three.get("objects", {}).get("payload", {}).get("measured_px"),
            "payload_error_px": three.get("objects", {}).get("payload", {}).get("error_px"),
            "payload_error_mm": three.get("objects", {}).get("payload", {}).get("error_mm_at_depth"),
            "screenshot": three.get("screenshot", {}).get("path"),
            "screenshot_sha256": three.get("screenshot", {}).get("sha256"),
        },
        "unity": {"probe_json": args.unity_json},
        "objects": {},
        "decision": {},
    }

    up = Path(args.unity_json)
    if not up.exists():
        res["unity"]["status"] = "pending_build"
        res["unity"]["note"] = ("Unity 编辑器/构建未就绪；探针 R3CompareProbe.cs 已就位，"
                                "打包版按 -r3probe -r3frame %d -r3quit 运行后重跑本脚本" % args.frame)
        res["decision"] = {"status": "unity_pending", "all_pass": False,
                           "threejs_side_pass": bool(three.get("decision", {}).get("payload_reproj_ok")),
                           "note": "不伪造 Unity 数字；构建后补"}
        out.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(res["decision"], ensure_ascii=False))
        print(f"[diff] unity pending -> {out}")
        return 2

    uni = load_json(up)
    frame_ok = int(uni.get("frame", -1)) == args.frame
    drone_u = uni.get("drone_unity") or []
    payload_u = uni.get("payload_unity") or []
    drone_enu = [drone_u[0], drone_u[2], drone_u[1]] if len(drone_u) == 3 else None
    payload_enu = [payload_u[0], payload_u[2], payload_u[1]] if len(payload_u) == 3 else None

    def delta(a, b):
        if a is None or b is None:
            return None
        d = [float(a[i]) - float(b[i]) for i in range(3)]
        return {"per_axis_m": d, "norm_m": math.sqrt(sum(v * v for v in d)),
                "max_abs_axis_m": max(abs(v) for v in d)}

    d_drone = delta(drone_enu, src_drone)
    d_payload = delta(payload_enu, src_payload)

    # 相机等价性：Unity 相机应 = drone + (4.2, 2.1, −5.0)（Unity 本地系）
    cam_u = uni.get("camera_unity") or []
    cam_ok = None
    cam_err = None
    if len(cam_u) == 3 and len(drone_u) == 3:
        exp = [drone_u[0] + 4.2, drone_u[1] + 2.1, drone_u[2] - 5.0]
        cam_err = math.dist(cam_u, exp)
        cam_ok = cam_err <= 0.001
    cam_params_ok = (abs(float(uni.get("camera_fov", -1)) - 55.0) < 1e-4 and
                     abs(float(uni.get("camera_near", -1)) - 0.05) < 1e-6 and
                     abs(float(uni.get("camera_far", -1)) - 6000.0) < 1e-3)

    # 像素：Unity 侧按探针世界坐标 + 相机反投；与 three 的「应有像素」应一致
    def project_unity_360(point_enu, eye_enu, target_enu):
        # Unity 帧 (E,U,N)，相机朝 target，fov 55，1280x720
        P = lambda p: [p[0], p[2], p[1]]
        eye = P(eye_enu)
        tgt = P(target_enu)
        p = P(point_enu)
        f = [tgt[i] - eye[i] for i in range(3)]
        n = math.sqrt(sum(v * v for v in f))
        f = [v / n for v in f]
        # Unity LookRotation: x = up × z, y = z × x
        up = [0.0, 1.0, 0.0]
        x = [up[1] * f[2] - up[2] * f[1], up[2] * f[0] - up[0] * f[2], up[0] * f[1] - up[1] * f[0]]
        xn = math.sqrt(sum(v * v for v in x))
        x = [v / xn for v in x]
        y = [f[1] * x[2] - f[2] * x[1], f[2] * x[0] - f[0] * x[2], f[0] * x[1] - f[1] * x[0]]
        d = [p[i] - eye[i] for i in range(3)]
        depth = sum(d[i] * f[i] for i in range(3))
        tan = math.tan(math.radians(55.0) / 2.0)
        nx = (sum(d[i] * x[i] for i in range(3)) / depth) / (tan * 1280.0 / 720.0)
        ny = (sum(d[i] * y[i] for i in range(3)) / depth) / tan
        return ((nx * 0.5 + 0.5) * 1280.0, (0.5 - ny * 0.5) * 720.0)

    px = None
    if payload_enu is not None:
        cam_enu = [cam_u[0], cam_u[2], cam_u[1]]
        px = list(project_unity_360(payload_enu, cam_enu, drone_enu))
    px_delta = None
    if px and res["threejs"]["payload_expected_px"]:
        px_delta = math.dist(px, res["threejs"]["payload_expected_px"])

    # 图像层实测：Unity 截图里的红块质心 vs three.js 截图里的红块质心
    uni_png = Path(uni.get("screenshot", "")) if uni.get("screenshot") else None
    uni_meas = red_centroid(uni_png, near_px=px) if uni_png else None
    img_delta = None
    if uni_meas and res["threejs"]["payload_measured_px"]:
        img_delta = math.dist(uni_meas["centroid_px"], res["threejs"]["payload_measured_px"])

    res["unity"].update({
        "status": "ok",
        "frame_ok": frame_ok,
        "probe_sha256": hashlib.sha256(up.read_bytes()).hexdigest().upper(),
        "drone_enu": drone_enu,
        "payload_enu": payload_enu,
        "payload_active": uni.get("payload_active"),
        "screenshot": uni.get("screenshot"),
        "screenshot_sha256": hashlib.sha256(uni_png.read_bytes()).hexdigest().upper()
        if uni_png and uni_png.exists() else None,
        "measured_payload_px": uni_meas["centroid_px"] if uni_meas else None,
        "measured_blob_px": uni_meas["n_px"] if uni_meas else None,
        "camera_unity": cam_u,
        "camera_fov": uni.get("camera_fov"),
        "camera_near": uni.get("camera_near"),
        "camera_far": uni.get("camera_far"),
        "camera_pose_err_m": cam_err,
        "payload_projected_px": px,
        "payload_projected_vs_three_expected_px": px_delta,
    })
    res["objects"] = {
        "drone": {"delta": d_drone},
        "payload": {
            "delta": d_payload,
            "unity_projected_px": px,
            "unity_measured_px": uni_meas["centroid_px"] if uni_meas else None,
            "three_measured_px": res["threejs"]["payload_measured_px"],
            "image_delta_px": img_delta,
        },
    }
    deltas = [d for d in (d_drone, d_payload) if d]
    all_mm_ok = bool(deltas) and max(d["max_abs_axis_m"] for d in deltas) * 1000.0 <= 1.0
    img_ok = None if img_delta is None else bool(img_delta <= 3.0)
    res["decision"] = {
        "status": "ok",
        "frame_pair_ok": bool(frame_ok and three_ok),
        "camera_pose_ok": bool(cam_ok),
        "camera_params_ok": bool(cam_params_ok),
        "position_gate_ok": all_mm_ok,
        "image_pixel_delta_ok": img_ok,
        "all_pass": bool(frame_ok and three_ok and cam_ok and cam_params_ok and all_mm_ok
                         and (img_ok is not False)),
        "gates": {"max_abs_axis_mm": 1.0, "image_pixel_delta_px": 3.0},
    }
    out.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")

    print(json.dumps({
        "drone_max_axis_mm": None if not d_drone else round(d_drone["max_abs_axis_m"] * 1000, 4),
        "payload_max_axis_mm": None if not d_payload else round(d_payload["max_abs_axis_m"] * 1000, 4),
        "camera_pose_err_mm": None if cam_err is None else round(cam_err * 1000, 4),
        "camera_params_ok": cam_params_ok,
        "analytic_pixel_delta_px": None if px_delta is None else round(px_delta, 3),
        "image_pixel_delta_px": None if img_delta is None else round(img_delta, 3),
        "all_pass": res["decision"]["all_pass"],
    }, ensure_ascii=False))
    print(f"[diff] -> {out}")
    return 0 if res["decision"]["all_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
