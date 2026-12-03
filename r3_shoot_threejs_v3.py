"""阶段 B · 双校区 v3 three.js 同机位截图（只读；不碰 Isaac）。

对每个校区、两种机位出图：
- `drone`  ：与旧查看器 `?shot=1` 完全等价（eye = drone + (4.2,2.1,5.0) three）；
- `overview`：校区包围盒俯视（与 Unity 探针的 -r3campusview 同式），用于人工看整块校园。

同时测量 drone 图里红色载荷的像素质心，和应有像素比。

用法::
    python r3_shoot_threejs_v3.py
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent
VIEWER = ROOT / "results" / "r3_campus_switch" / "threejs"
OUT = VIEWER / "shots"
SRC = ROOT / "results" / "r3_pair_consistency" / "udp_side.jsonl"
EDGE = Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
FRAME = 3284

W, H = 1280, 720
TAN = math.tan(math.radians(55) / 2)


def enu_to_three(p):
    return np.array([p[0], p[2], -p[1]], dtype=float)


def project_enu(point, eye, target):
    e3, t3 = enu_to_three(eye), enu_to_three(target)
    up3 = enu_to_three([0, 0, 1])
    f = t3 - e3; f /= np.linalg.norm(f)
    r = np.cross(f, up3); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    d = enu_to_three(point) - e3
    depth = float(np.dot(d, f))
    nx = (float(np.dot(d, r)) / depth) / (TAN * W / H)
    ny = (float(np.dot(d, u)) / depth) / TAN
    return ((nx * .5 + .5) * W, (.5 - ny * .5) * H, depth)


def red_centroid(png: Path, near_px=None):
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
        stack = [(y0, x0)]; seen[y0, x0] = True; pts = []
        while stack:
            y, x = stack.pop(); pts.append((x, y))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < mask.shape[0] and 0 <= xx < mask.shape[1] \
                            and mask[yy, xx] and not seen[yy, xx]:
                        seen[yy, xx] = True; stack.append((yy, xx))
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


def wait_state(http_port, timeout=25.0):
    url = f"http://127.0.0.1:{http_port}/state"
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            with urllib.request.urlopen(url, timeout=1.0) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            if data.get("state") is not None:
                return data["state"]
        except Exception:
            pass
        time.sleep(0.25)
    raise SystemExit("bridge 没收到状态")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--http-port", type=int, default=8110)
    ap.add_argument("--udp-port", type=int, default=47862)
    ap.add_argument("--campus", default="chengguan,yuzhong")
    ap.add_argument("--virtual-time-ms", type=int, default=40000)
    args = ap.parse_args()

    OUT.mkdir(parents=True, exist_ok=True)
    rows = [json.loads(l) for l in SRC.read_text(encoding="utf-8").splitlines() if l.strip()]
    state = next(r for r in rows if int(r["frame"]) == FRAME)
    drone = np.array(state["drone"]["pos"], dtype=float)
    payload = np.array(state["objects"]["payload"]["pos"], dtype=float)
    eye = drone + np.array([4.2, -5.0, 2.1])
    exp_x, exp_y, depth = project_enu(payload, eye, drone)
    exp_px = (exp_x, exp_y)

    bridge_log = (OUT / "bridge.log").open("w", encoding="utf-8")
    bridge = subprocess.Popen(
        [sys.executable, "-u", "-X", "utf8", str(ROOT / "r3_frontend_bridge.py"),
         "--udp-port", str(args.udp_port), "--http-port", str(args.http_port), "--root", str(VIEWER)],
        stdout=bridge_log, stderr=subprocess.STDOUT, cwd=str(ROOT))
    replay = subprocess.Popen(
        [sys.executable, "-u", "-X", "utf8", str(ROOT / "r3_udp_replay.py"),
         "--addr", f"127.0.0.1:{args.udp_port}", "--src", str(SRC),
         "--frame", str(FRAME), "--hz", "30", "--secs", "180"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=str(ROOT))

    results = {}
    try:
        got = wait_state(args.http_port)
        if int(got.get("frame", -1)) != FRAME:
            raise SystemExit(f"bridge frame={got.get('frame')} != {FRAME}")
        for campus in [c.strip() for c in args.campus.split(",") if c.strip()]:
            for mode in ("drone", "overview"):
                name = f"{campus}_{mode}.png"
                shot = OUT / name
                cmd = [str(EDGE), "--headless=new", "--hide-scrollbars",
                       "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                       "--force-device-scale-factor=1", f"--window-size={W},{H}",
                       f"--user-data-dir={tempfile.mkdtemp(prefix='r3edge_')}",
                       f"--virtual-time-budget={args.virtual_time_ms}",
                       f"--screenshot={shot}",
                       f"http://127.0.0.1:{args.http_port}/?shot=1&campus={campus}&cam={mode}"]
                t0 = time.time()
                with (OUT / f"{campus}_{mode}.edge.log").open("w", encoding="utf-8") as fh:
                    subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT,
                                   timeout=args.virtual_time_ms / 1000.0 + 90.0)
                if not shot.exists():
                    raise SystemExit(f"截图没生成: {shot}")
                entry = {"path": str(shot), "bytes": shot.stat().st_size,
                         "sha256": hashlib.sha256(shot.read_bytes()).hexdigest().upper(),
                         "url": f"?shot=1&campus={campus}&cam={mode}",
                         "elapsed_s": round(time.time() - t0, 1)}
                if mode == "drone":
                    m = red_centroid(shot, near_px=exp_px)
                    entry["expected_payload_px"] = list(exp_px)
                    entry["measured_payload_px"] = m["centroid_px"] if m else None
                    entry["error_px"] = m["dist_to_expected_px"] if m else None
                    entry["depth_m"] = depth
                results[f"{campus}_{mode}"] = entry
                print(f"[shot] {campus}/{mode} {shot.stat().st_size} B in {entry['elapsed_s']}s "
                      f"err={entry.get('error_px')}", flush=True)
    finally:
        for p in (replay, bridge):
            try:
                p.terminate(); p.wait(timeout=5)
            except Exception:
                pass
        bridge_log.close()

    out = {"task": "stage B dual-campus v3 three.js shots", "frame": FRAME,
           "viewer": str(VIEWER), "shots": results,
           "state": {"drone_enu": drone.tolist(), "payload_enu": payload.tolist()},
           "camera_drone": {"eye_enu": eye.tolist(), "target_enu": drone.tolist(),
                            "fov": 55, "near": 0.05, "far": 6000}}
    (OUT / "result.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[shot] -> {OUT / 'result.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
