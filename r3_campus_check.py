"""阶段 B · 截图里「校园是否真的渲染」的客观检查（只读图片，不碰 Unity/Isaac）.

动机：campus GLB 加载异常被 catch 后，机体/载荷/HUD 仍然正常，肉眼容易漏掉「校园没渲」。
本脚本用边缘密度（排除 HUD 区域）量化场景几何量；先用三张图定基线：
- three.js 同机位图（校园在）：应高；
- Unity 无校园图（只有天空/地面/机体）：应低；
- 修好后的 Unity 图：应回到 three.js 量级。

用法::
    python r3_campus_check.py --shot <png> [--ref <threejs.png>] [--hud 460x230]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

# 经验基线（2026-11-09 用两张图定：three.js 有校园 0.0182/0.166；Unity 无校园 0.00043/0.049）
DEFAULT_THRESHOLD = 0.005  # 边缘像素占非 HUD 区域比例


def metrics(png: Path, hud_w: int, hud_h: int) -> dict:
    im = Image.open(png).convert("L")
    a = np.asarray(im).astype(np.float32)
    h, w = a.shape
    gy, gx = np.gradient(a)
    mag = np.sqrt(gx * gx + gy * gy)
    mask = np.ones_like(a, dtype=bool)
    mask[: min(hud_h, h), : min(hud_w, w)] = False  # 排除左上 HUD
    valid = int(mask.sum())
    edges = (mag > 25.0) & mask
    edge_px = int(edges.sum())
    # 局部方差（另一种几何量）：16x16 网格里有内容的格子比例
    gh, gw = h // 16, w // 16
    tile_var = []
    for ty in range(gh):
        for tx in range(gw):
            block = a[ty * 16:(ty + 1) * 16, tx * 16:(tx + 1) * 16]
            tile_var.append(float(block.std()))
    tiles = np.array(tile_var)
    return {
        "path": str(png),
        "size": [w, h],
        "edge_px": edge_px,
        "edge_ratio": edge_px / max(1, valid),
        "busy_tiles_ratio_std8": float((tiles > 8.0).mean()),
        "busy_tiles_ratio_std20": float((tiles > 20.0).mean()),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--shot", required=True)
    ap.add_argument("--ref", default="")
    ap.add_argument("--hud", default="460x230")
    ap.add_argument("--threshold", type=float, default=DEFAULT_THRESHOLD)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    hud_w, _, hud_h = args.hud.partition("x")
    m = metrics(Path(args.shot), int(hud_w), int(hud_h))
    ref = metrics(Path(args.ref), int(hud_w), int(hud_h)) if args.ref else None
    decision = {
        "campus_likely_present": bool(m["edge_ratio"] >= args.threshold
                                      and m["busy_tiles_ratio_std20"] >= 0.10),
        "threshold_edge_ratio": args.threshold,
        "threshold_busy_tiles_std20": 0.10,
        "note": "粗判：校园有大量建筑边缘；空场景只有天空/地面/机体。最终仍以人眼确认。",
    }
    res = {"shot": m, "ref": ref, "decision": decision}
    print(json.dumps(res, ensure_ascii=False, indent=2))
    if args.out:
        Path(args.out).write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if decision["campus_likely_present"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
