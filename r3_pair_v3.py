"""阶段 B · v3 两侧 pair（用新 three.js viewer 实拍，不再引用 v2 单校区图）.

每个 pair 单独一份 JSON，机位不同不混：
- yuzhong_drone：three.js `yuzhong_drone.png` ↔ Unity `final_yuzhong`（同机位）
- chengguan_overview：three.js `chengguan_overview.png` ↔ Unity `run_chengguan_view`（同俯视机位）
- chengguan_drone：three.js `chengguan_drone.png` ↔ Unity `final_chengguan`（馆内，仅载荷像素旁证）

门：位置差 ≤1 mm、载荷像素差 ≤3 px（仅同机位且载荷可测时）；相机位姿误差记录。
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent
V3 = ROOT / "results" / "r3_campus_switch" / "threejs"
VER = ROOT / "results" / "r3_campus_switch" / "verify"
SRC = ROOT / "results" / "r3_pair_consistency" / "udp_side.jsonl"
FRAME = 3284
W, H = 1280, 720
TAN = math.tan(math.radians(55) / 2)


def project_enu(point, eye, target):
    e3 = np.array([eye[0], eye[2], -eye[1]], float)
    t3 = np.array([target[0], target[2], -target[1]], float)
    p3 = np.array([point[0], point[2], -point[1]], float)
    up = np.array([0.0, 1.0, 0.0])
    f = t3 - e3; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    d = p3 - e3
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
    seen = np.zeros(mask.shape, dtype=bool); found = []
    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if seen[y0, x0]:
            continue
        stack = [(y0, x0)]; seen[y0, x0] = True; pts = []
        while stack:
            y, x = stack.pop(); pts.append((x, y))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < mask.shape[0] and 0 <= xx < mask.shape[1] and mask[yy, xx] and not seen[yy, xx]:
                        seen[yy, xx] = True; stack.append((yy, xx))
        if len(pts) >= 3:
            a = np.array(pts, float)
            found.append({"n_px": len(pts), "centroid_px": [float(a[:, 0].mean()), float(a[:, 1].mean())]})
    if not found:
        return None
    if near_px is None:
        return max(found, key=lambda d: d["n_px"])
    best = min(found, key=lambda d: math.dist(d["centroid_px"], near_px))
    best["dist_to_expected_px"] = math.dist(best["centroid_px"], near_px)
    return best


def phase(img_a: Path, img_b: Path, hud=(480, 420), drone_box=None):
    a = np.asarray(Image.open(img_a).convert("L")).astype(float)
    b = np.asarray(Image.open(img_b).convert("L")).astype(float)
    def edges(x):
        gy, gx = np.gradient(x); return np.hypot(gx, gy)
    ea, eb = edges(a), edges(b)
    mask = np.ones_like(ea, bool)
    mask[:hud[1], :hud[0]] = False
    mask[-30:, :] = False
    if drone_box:
        x0, y0, x1, y1 = drone_box
        mask[y0:y1, x0:x1] = False
    ea *= mask; eb *= mask
    Fa, Fb = np.fft.fft2(ea - ea.mean()), np.fft.fft2(eb - eb.mean())
    R = Fa * np.conj(Fb); R /= (np.abs(R) + 1e-9)
    c = np.fft.fftshift(np.fft.ifft2(R).real)
    h, w = c.shape
    yy, xx = np.unravel_index(np.argmax(c), c.shape)
    dx, dy = int(xx - w // 2), int(yy - h // 2)
    ea0, eb0 = ea - ea.mean(), eb - eb.mean()
    ncc = float((ea0 * eb0).sum() / np.sqrt((ea0 * ea0).sum() * (eb0 * eb0).sum()))
    return {"peak_shift_px": [dx, dy], "edge_ncc": ncc, "aligned": bool(dx == 0 and dy == 0 and ncc >= 0.5)}


def main() -> int:
    rows = [json.loads(l) for l in SRC.read_text(encoding="utf-8").splitlines() if l.strip()]
    state = next(r for r in rows if int(r["frame"]) == FRAME)
    src_drone = np.array(state["drone"]["pos"], float)
    src_payload = np.array(state["objects"]["payload"]["pos"], float)

    pairs = [
        ("pair_yuzhong_drone.json", "drone", "yuzhong",
         V3 / "shots" / "yuzhong_drone.png", VER / "final_yuzhong" / "unity_compare.png",
         VER / "final_yuzhong" / "r3_compare_probe.json", (590, 320, 700, 410), True),
        ("pair_chengguan_overview.json", "overview", "chengguan",
         V3 / "shots" / "chengguan_overview.png", VER / "run_chengguan_view" / "unity_compare.png",
         VER / "run_chengguan_view" / "r3_compare_probe.json", None, False),
        ("pair_chengguan_drone.json", "drone", "chengguan",
         V3 / "shots" / "chengguan_drone.png", VER / "final_chengguan" / "unity_compare.png",
         VER / "final_chengguan" / "r3_compare_probe.json", (590, 320, 700, 410), True),
    ]

    for name, mode, campus, three_png, unity_png, probe_png, drone_box, pixel_gate in pairs:
        probe = json.loads(probe_png.read_text(encoding="utf-8"))
        drone_u = probe["drone_unity"]; payload_u = probe["payload_unity"]
        drone_enu = [drone_u[0], drone_u[2], drone_u[1]]
        payload_enu = [payload_u[0], payload_u[2], payload_u[1]]
        d_drone = [drone_enu[i] - src_drone[i] for i in range(3)]
        d_payload = [payload_enu[i] - src_payload[i] for i in range(3)]

        # 相机：drone 机位可算期望；overview 用 probe 的 bounds 复算 three/unity 同式
        if mode == "drone":
            eye = list(src_drone + np.array([4.2, -5.0, 2.1]))
            target = list(src_drone)
            cam_err = math.dist(probe["camera_unity"], [eye[0], eye[2], eye[1]])
        else:
            c = probe.get("campus_bounds_center") or [0, 0, 0]
            s = probe.get("campus_bounds_size") or [1, 1, 1]
            r = math.sqrt(sum((v / 2) ** 2 for v in s))
            eye = [c[0], c[2] - r * 1.1, c[1] + r * 1.1]  # ENU
            target = [c[0], c[2], c[1]]
            exp_unity = [eye[0], eye[2], eye[1]]
            cam_err = math.dist(probe["camera_unity"], exp_unity)

        exp_px = project_enu(src_payload, eye, target)
        three_meas = red_centroid(three_png, near_px=(exp_px[0], exp_px[1])) if pixel_gate else None
        unity_meas = red_centroid(unity_png, near_px=(exp_px[0], exp_px[1])) if pixel_gate else None
        px_delta = (math.dist(three_meas["centroid_px"], unity_meas["centroid_px"])
                    if (three_meas and unity_meas) else None)

        comp = phase(three_png, unity_png, drone_box=drone_box)
        pos_ok = bool(max(max(abs(v) for v in d_drone), max(abs(v) for v in d_payload)) * 1000 <= 1.0)
        px_ok = None if px_delta is None else bool(px_delta <= 3.0)
        all_pass = bool(pos_ok and comp["aligned"] and (px_ok is not False))

        out = {
            "task": f"stage B v3 pair {campus}/{mode} (three.js v3 viewer vs Unity)",
            "frame": FRAME,
            "camera_mode": mode,
            "gates": {"position_mm": 1.0, "payload_px": 3.0,
                      "payload_px_applicable": pixel_gate},
            "three": {"shot": str(three_png), "sha256": hashlib.sha256(three_png.read_bytes()).hexdigest().upper()},
            "unity": {"shot": str(unity_png), "sha256": hashlib.sha256(unity_png.read_bytes()).hexdigest().upper(),
                      "probe": str(probe_png)},
            "camera": {"three_eye_enu": eye, "three_target_enu": target,
                       "unity_camera_unity": probe["camera_unity"],
                       "pose_err_m": cam_err,
                       "fov": probe["camera_fov"], "near": probe["camera_near"], "far": probe["camera_far"]},
            "objects": {
                "drone": {"unity_enu": drone_enu, "source_enu": src_drone.tolist(),
                          "delta_per_axis_m": d_drone, "max_axis_mm": max(abs(v) for v in d_drone) * 1000},
                "payload": {"unity_enu": payload_enu, "source_enu": src_payload.tolist(),
                            "delta_per_axis_m": d_payload, "max_axis_mm": max(abs(v) for v in d_payload) * 1000},
            },
            "payload_px": {"expected": [exp_px[0], exp_px[1]],
                           "three_measured": three_meas["centroid_px"] if three_meas else None,
                           "unity_measured": unity_meas["centroid_px"] if unity_meas else None,
                           "delta_px": px_delta,
                           "note": "overview 机位下载荷仅几像素，不做像素门；以 drone 机位 pair 为像素证据"
                           if not pixel_gate else ""},
            "composition": comp,
            "decision": {"position_ok": pos_ok, "payload_px_ok": px_ok,
                         "composition_ok": comp["aligned"], "all_pass": all_pass},
        }
        (V3 / name).write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
        print(name, "pos_ok=", pos_ok, "px_delta=", None if px_delta is None else round(px_delta, 3),
              "comp=", comp["peak_shift_px"], round(comp["edge_ncc"], 4), "all=", all_pass)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
