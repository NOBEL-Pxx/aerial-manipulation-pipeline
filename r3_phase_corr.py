"""阶段 B · 两侧构图一致性：边缘图相位相关（排除 HUD/机体，找全局位移）.

用途：同 seed 同机位下，若校园变换一致，两侧边缘图的互相关峰应在 (0,0)；
若镜像/旋转/缩放未修，峰会跑到几十~上百像素外。比逐点目视可靠。

用法::
    python r3_phase_corr.py --a threejs.png --b unity.png --out phase_corr.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image


def edges(gray: np.ndarray) -> np.ndarray:
    gy, gx = np.gradient(gray)
    return np.hypot(gx, gy)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True, help="three.js 截图")
    ap.add_argument("--b", required=True, help="Unity 截图")
    ap.add_argument("--out", default="")
    ap.add_argument("--hud", default="480x240", help="左上 HUD 遮罩 (w x h)")
    ap.add_argument("--drone", default="590,320,700,410", help="机体/载荷遮罩 x0,y0,x1,y1")
    ap.add_argument("--min-ncc", type=float, default=0.5)
    args = ap.parse_args()

    pa, pb = Path(args.a), Path(args.b)
    a = np.asarray(Image.open(pa).convert("L")).astype(float)
    b = np.asarray(Image.open(pb).convert("L")).astype(float)
    if a.shape != b.shape:
        raise SystemExit(f"尺寸不一致：{a.shape} vs {b.shape}")

    ea, eb = edges(a), edges(b)
    hud_w, _, hud_h = args.hud.partition("x")
    x0, y0, x1, y1 = [int(v) for v in args.drone.split(",")]
    mask = np.ones_like(ea, dtype=bool)
    mask[: int(hud_h), : int(hud_w)] = False
    mask[y0:y1, x0:x1] = False
    mask[-30:, :] = False
    ea = ea * mask
    eb = eb * mask

    Fa = np.fft.fft2(ea - ea.mean())
    Fb = np.fft.fft2(eb - eb.mean())
    R = Fa * np.conj(Fb)
    R /= (np.abs(R) + 1e-9)
    c = np.fft.fftshift(np.fft.ifft2(R).real)
    h, w = c.shape
    yy, xx = np.unravel_index(np.argmax(c), c.shape)
    dx, dy = int(xx - w // 2), int(yy - h // 2)

    ea0 = ea - ea.mean()
    eb0 = eb - eb.mean()
    ncc0 = float((ea0 * eb0).sum() / np.sqrt((ea0 * ea0).sum() * (eb0 * eb0).sum()))

    res = {
        "task": "stage B composition consistency via edge phase correlation",
        "a": {"path": str(pa), "sha256": hashlib.sha256(pa.read_bytes()).hexdigest().upper()},
        "b": {"path": str(pb), "sha256": hashlib.sha256(pb.read_bytes()).hexdigest().upper()},
        "mask": {"hud": [int(hud_w), int(hud_h)], "drone": [x0, y0, x1, y1], "footer_px": 30},
        "peak_shift_px": [dx, dy],
        "peak_value": float(c[yy, xx]),
        "edge_ncc_at_zero": ncc0,
        "decision": {
            "aligned": bool(dx == 0 and dy == 0 and ncc0 >= args.min_ncc),
            "gate": {"shift_px": [0, 0], "min_edge_ncc": args.min_ncc},
        },
    }
    if args.out:
        Path(args.out).write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"peak_shift_px": [dx, dy], "peak": round(float(c[yy, xx]), 4),
                      "edge_ncc": round(ncc0, 4), "aligned": res["decision"]["aligned"]},
                     ensure_ascii=False))
    return 0 if res["decision"]["aligned"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
