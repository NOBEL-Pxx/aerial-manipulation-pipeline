"""阶段 B · 同 seed 同机位前端截图与像素测量（three.js；Unity 构建后接同一脚本）.

流程（全只读）：
1. 起 `r3_frontend_bridge.py`（HTTP 8099，UDP 只收）；
2. 用 `r3_udp_replay.py` 把**同一帧**以 30 Hz 重复发给前端（同种子录制；
   默认 frame 3284，源 `results/r3_pair_consistency/udp_side.jsonl`，已证与 Isaac 真值逐位一致）；
3. 无头 Edge 打开 `/?shot=1`，相机由 viewer.js 固定为「机体 + (4.2,2.1,5.0) three 坐标」；
4. 用 §2 的投影公式算载荷/机体的**应有像素**，在截图里找红载荷块质心，量误差；
5. 落盘截图 + `result.json`（含每物体应有/实测像素、误差 px 与折算 mm）。

用法::

    python r3_frontend_shot.py --frame 3284 --out-dir results/r3_frontend_verify
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent
DEFAULT_SRC = ROOT / "results" / "r3_pair_consistency" / "udp_side.jsonl"
EDGE = Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")

W, H = 1280, 720
FOV_DEG = 55.0
NEAR, FAR = 0.05, 6000.0
TAN = math.tan(math.radians(FOV_DEG) / 2.0)
FOCAL_PX = (H / 2.0) / TAN

M = np.array([[1.0, 0.0, 0.0],
              [0.0, 0.0, 1.0],
              [0.0, -1.0, 0.0]])
MT = M.T


def enu_to_three(p):
    return M @ np.asarray(p, dtype=float)


def project_enu(point_enu, eye_enu, target_enu):
    eye3, tgt3 = enu_to_three(eye_enu), enu_to_three(target_enu)
    up3 = enu_to_three([0.0, 0.0, 1.0])
    f = tgt3 - eye3
    f /= np.linalg.norm(f)
    r = np.cross(f, up3)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    d = enu_to_three(point_enu) - eye3
    depth = float(np.dot(d, f))
    nx = (float(np.dot(d, r)) / depth) / (TAN * (W / H))
    ny = (float(np.dot(d, u)) / depth) / TAN
    return ((nx * 0.5 + 0.5) * W, (0.5 - ny * 0.5) * H), depth


def red_mask(arr: np.ndarray) -> np.ndarray:
    r = arr[:, :, 0].astype(np.int16)
    g = arr[:, :, 1].astype(np.int16)
    b = arr[:, :, 2].astype(np.int16)
    return (r > 70) & (r > 1.45 * g) & (r > 1.45 * b)


def blobs(mask: np.ndarray, min_px: int = 3) -> list[dict]:
    ys, xs = np.nonzero(mask)
    seen = np.zeros(mask.shape, dtype=bool)
    out = []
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
        if len(pts) >= min_px:
            pts_a = np.array(pts, dtype=float)
            out.append({"n_px": len(pts),
                        "centroid_px": [float(pts_a[:, 0].mean()), float(pts_a[:, 1].mean())],
                        "bbox_px": [float(pts_a[:, 0].min()), float(pts_a[:, 1].min()),
                                    float(pts_a[:, 0].max()), float(pts_a[:, 1].max())]})
    out.sort(key=lambda d: -d["n_px"])
    return out


def wait_state(http_port: int, timeout_s: float = 20.0):
    url = f"http://127.0.0.1:{http_port}/state"
    t0 = time.time()
    last = None
    while time.time() - t0 < timeout_s:
        try:
            with urllib.request.urlopen(url, timeout=1.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            last = data.get("state")
            if last is not None:
                return last, data.get("stats")
        except Exception as exc:  # noqa: BLE001
            last = str(exc)
        time.sleep(0.2)
    raise SystemExit(f"桥在 {timeout_s}s 内没收到状态：{last}")


def main() -> int:
    global W, H
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=str(DEFAULT_SRC))
    ap.add_argument("--frame", type=int, default=3284)
    ap.add_argument("--out-dir", default=str(ROOT / "results" / "r3_frontend_verify"))
    ap.add_argument("--http-port", type=int, default=8099)
    ap.add_argument("--udp-port", type=int, default=47800)
    ap.add_argument("--width", type=int, default=W)
    ap.add_argument("--height", type=int, default=H)
    ap.add_argument("--virtual-time-ms", type=int, default=30000)
    args = ap.parse_args()

    W, H = args.width, args.height
    focal_px = (H / 2.0) / TAN
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    shot = out / f"threejs_seed1106_frame{args.frame}.png"
    marked = out / f"threejs_seed1106_frame{args.frame}_marked.png"
    bridge_log = out / "threejs_bridge.log"
    edge_log = out / "threejs_edge.log"

    src = Path(args.src)
    if not src.exists():
        raise SystemExit(f"录制不存在：{src}")
    rows = [json.loads(l) for l in src.read_text(encoding="utf-8").splitlines() if l.strip()]
    by_frame = {int(r.get("frame", -1)): r for r in rows}
    if args.frame not in by_frame:
        raise SystemExit(f"frame {args.frame} 不在录制里")
    state = by_frame[args.frame]
    drone = np.array(state["drone"]["pos"], dtype=float)
    payload = np.array(state["objects"]["payload"]["pos"], dtype=float)

    bridge = subprocess.Popen(
        [sys.executable, "-u", "-X", "utf8", str(ROOT / "r3_frontend_bridge.py"),
         "--udp-port", str(args.udp_port), "--http-port", str(args.http_port)],
        stdout=open(bridge_log, "w", encoding="utf-8"),
        stderr=subprocess.STDOUT, cwd=str(ROOT))
    replay = subprocess.Popen(
        [sys.executable, "-u", "-X", "utf8", str(ROOT / "r3_udp_replay.py"),
         "--addr", f"127.0.0.1:{args.udp_port}", "--src", str(src),
         "--frame", str(args.frame), "--hz", "30", "--secs", "90"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=str(ROOT))

    try:
        got, stats = wait_state(args.http_port, 20.0)
        # 收到的必须就是回放帧
        if int(got.get("frame", -1)) != args.frame:
            raise SystemExit(f"桥收到 frame={got.get('frame')}，不是回放帧 {args.frame}")
        print(f"[shot] bridge state frame={got['frame']} packets={stats.get('packets')} "
              f"age={stats.get('age_s')}s rate={stats.get('rate_hz_5s')}Hz", flush=True)

        prof = Path(tempfile.mkdtemp(prefix="r3edge_"))
        cmd = [str(EDGE), "--headless=new", "--hide-scrollbars",
               "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
               "--force-device-scale-factor=1",
               f"--window-size={W},{H}",
               f"--user-data-dir={prof}",
               f"--virtual-time-budget={args.virtual_time_ms}",
               f"--screenshot={shot}",
               f"http://127.0.0.1:{args.http_port}/?shot=1"]
        t0 = time.time()
        with open(edge_log, "w", encoding="utf-8") as fh:
            proc = subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT,
                                  timeout=max(60.0, args.virtual_time_ms / 1000.0 + 60.0))
        print(f"[shot] edge exit={proc.returncode} in {time.time() - t0:.1f}s -> {shot}",
              flush=True)
        if not shot.exists():
            raise SystemExit(f"截图没生成，看 {edge_log}")
    finally:
        for p in (replay, bridge):
            try:
                p.terminate()
                p.wait(timeout=5)
            except Exception:  # noqa: BLE001
                pass

    img = Image.open(shot).convert("RGB")
    arr = np.asarray(img)
    h, w = arr.shape[:2]

    # 相机：viewer.js ?shot=1 = 机体 + (4.2,2.1,5.0)（three）→ ENU 偏移 (4.2,−5.0,2.1)
    eye_enu = drone + np.array([4.2, -5.0, 2.1])
    tgt_enu = drone.copy()
    exp_payload, depth_payload = project_enu(payload, eye_enu, tgt_enu)
    exp_drone, depth_drone = project_enu(drone, eye_enu, tgt_enu)

    mask = red_mask(arr)
    found = blobs(mask)
    nearest = None
    for b in found:
        d = math.dist(b["centroid_px"], exp_payload)
        if nearest is None or d < nearest["dist_px"]:
            nearest = {**b, "dist_px": d}

    res = {
        "task": "stage B same-seed / same-camera frontend screenshot measurement (three.js)",
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "source": {"jsonl": str(src), "frame": args.frame,
                   "note": "seed 1106，r3_pair_consistency 已证与 Isaac 同帧真值逐位一致"},
        "screenshot": {"path": str(shot), "size_px": [w, h],
                       "sha256": hashlib.sha256(shot.read_bytes()).hexdigest().upper(),
                       "edge_log": str(edge_log), "bridge_log": str(bridge_log)},
        "camera": {
            "engine": "three.js", "fov_deg": FOV_DEG, "near": NEAR, "far": FAR,
            "aspect": w / h, "up_enu": [0.0, 0.0, 1.0],
            "offset_enu_from_drone": [4.2, -5.0, 2.1],
            "eye_enu": eye_enu.tolist(), "target_enu": tgt_enu.tolist(),
            "note": "viewer.js ?shot=1 固定机位；等价 Unity 机位 = drone + (4.2,2.1,−5.0)，fov 55/far 6000",
        },
        "state": {"drone_enu": drone.tolist(), "drone_quat_wxyz": state["drone"]["quat_wxyz"],
                  "payload_enu": payload.tolist(),
                  "payload_quat_wxyz": state["objects"]["payload"]["quat_wxyz"],
                  "arm_q_rad": state.get("arm", {}).get("q_rad")},
        "objects": {
            "payload": {
                "expected_px": list(exp_payload),
                "depth_m": depth_payload,
                "blobs_found": len(found),
                "measured_px": nearest["centroid_px"] if nearest else None,
                "measured_blob_px": nearest["n_px"] if nearest else None,
                "error_px": nearest["dist_px"] if nearest else None,
                "error_mm_at_depth": (nearest["dist_px"] * depth_payload / focal_px * 1000.0)
                if nearest else None,
            },
            "drone": {"expected_px": list(exp_drone), "depth_m": depth_drone,
                      "note": "相机 target 即机体原点，机体恒在画面中心；仅作坐标自检"},
        },
        "red_blobs": found[:12],
        "all_red_pixels": int(mask.sum()),
        "decision": {
            "payload_found": nearest is not None,
            "payload_reproj_ok": bool(nearest and nearest["dist_px"] <= 2.0),
            "gate_px": 2.0,
            "note": "Unity 侧构建后用同一脚本/同一帧/同一机位测量，再做两侧像素差 ≤3 px 的对照",
        },
    }
    (out / "result.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")

    # 标注图：十字 = 应有位置，圈 = 实测质心
    draw = ImageDraw.Draw(img)
    for (x, y), color in ((exp_payload, (0, 255, 255)), (exp_drone, (255, 255, 0))):
        draw.line([(x - 12, y), (x + 12, y)], fill=color, width=1)
        draw.line([(x, y - 12), (x, y + 12)], fill=color, width=1)
        draw.ellipse([x - 6, y - 6, x + 6, y + 6], outline=color, width=1)
    if nearest:
        mx, my = nearest["centroid_px"]
        draw.ellipse([mx - 4, my - 4, mx + 4, my + 4], outline=(255, 0, 255), width=1)
    img.save(marked)

    print(json.dumps({"payload_expected_px": [round(v, 2) for v in exp_payload],
                      "payload_measured_px": [round(v, 2) for v in (nearest["centroid_px"] if nearest else [])],
                      "error_px": round(nearest["dist_px"], 2) if nearest else None,
                      "error_mm": round(nearest["dist_px"] * depth_payload / focal_px * 1000, 1) if nearest else None,
                      "blobs": len(found)}, ensure_ascii=False))
    print(f"[shot] result -> {out / 'result.json'}")
    return 0 if res["decision"]["payload_reproj_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
