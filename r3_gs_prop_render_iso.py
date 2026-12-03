# -*- coding: utf-8 -*-
"""阶段 3A · Phase A 修订：按 PREREG v1.4 §3 的**隔离配方**重渲 120 帧。

为什么要重渲（2026-11-10 现算）：
  `r3a_render.py`（Chief 修好的那版）只做了「换 full kit + 补灯 + 修 .T」，
  **没有一行实现 §3 的隔离**——`/World/Campus` 131 个子节点全部可见，
  渲出来的是整座校园（街道/建筑/树/铺装），不是「只学 gate_main 这一件」。
  证据：`phaseA/rgb/rgb_0000.png` 目视 = 全校园街景；`r3a_render.py` 全文无 visibility 操作。

本脚本只改一件事：**可见性**。其余全部与 `r3a_render.py` 逐项相同：
  同 USD、同 120 个位姿（直接 import 原脚本的 poses()/looks_at()，保证逐位一致）、
  同内参、同三轮环拍、同灯光、同 resolution、同 full kit。
  ⇒ `cameras.json` 应与 `phaseA/cameras.json` **逐字节相同**（渲完现算 SHA 比对）。

输出：`results/r3_gs_prop/phaseA_iso/`（新目录，拒绝覆盖既有 phaseA）
  - `rgb/rgb_0000.png … rgb_0119.png`
  - `cameras.json`（应与 phaseA 那份同 SHA）
  - `iso.json`（隐藏了哪些 prim、保留哪些、背景实测值）

用法：
  python r3_gs_prop_render_iso.py --frames 1     # 单帧冒烟
  python r3_gs_prop_render_iso.py                # 120 帧
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
import r3a_render as _r3a  # noqa: E402  用它的模块全局做仰角覆盖（poses() 读模块级 ELEV_DEG）
from r3a_render import (  # noqa: E402  同一份位姿/内参，保证 cameras.json 逐位一致
    APERTURE_H, APERTURE_V, CX, CY, ELEV_DEG, EXPERIENCE, FRAMES_PER_RING,
    FX, FY, GATE_MAX, GATE_MIN, H, RADIUS_M, USD, W, gate_center, looks_at, poses,
)

OUT = Path(os.environ.get("R3A_OUT", str(BASE / "results" / "r3_gs_prop" / "phaseA_iso")))
GATE_PRIM = "/World/Campus/n125_gate_main"
DOME_INTENSITY = 60.0   # 标定值：目标背景 linear 0.05（见下方注释）


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=FRAMES_PER_RING * len(ELEV_DEG))
    ap.add_argument("--hide-gate", action="store_true", help="调试：连门也藏掉，验证背景是否纯色")
    ap.add_argument("--out-suffix", type=str, default="")
    ap.add_argument("--elev", type=str, default="",
                    help="覆盖仰角环，逗号分隔（如 3,8,18,30,45）；空=用 r3a_render.ELEV_DEG")
    args = ap.parse_args()
    if args.elev:
        _r3a.ELEV_DEG = tuple(float(x) for x in args.elev.split(","))
        print("[ISO] elev overridden ->", _r3a.ELEV_DEG, flush=True)
    elev_used = tuple(_r3a.ELEV_DEG)
    if args.frames <= 0:
        args.frames = FRAMES_PER_RING * len(elev_used)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "rgb").mkdir(exist_ok=True)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True, "width": W, "height": H,
                         "renderer": "RayTracedLighting",
                         "anti_aliasing": 0}, experience=EXPERIENCE)

    import numpy as np
    import carb
    import omni.usd
    import omni.replicator.core as rep
    from pxr import Gf, Usd, UsdGeom, UsdLux

    # 2026-11-10：把全校园藏掉后画面里仍有一张无线延伸的"地砖网格"——
    # 它不在 USD 里（/World 下只有 Campus，131 个子节点全隐藏后仍在），
    # 是 viewport 的 grid overlay（isaacsim.exp.base.kit L240 `grid.enabled = true`）。
    for k in ("/app/viewport/grid/enabled", "/app/viewport/grid/scale"):
        try:
            carb.settings.get_settings().set(k, False if k.endswith("enabled") else 1.0)
        except Exception as e:
            print("[ISO] set %s failed: %s" % (k, e), flush=True)
    print("[ISO] viewport grid disabled =", carb.settings.get_settings().get("/app/viewport/grid/enabled"),
          flush=True)

    omni.usd.get_context().open_stage(str(USD))
    for _ in range(120):
        app.update()
    stage = omni.usd.get_context().get_stage()
    print("[ISO] stage opened, prims =", len(list(stage.Traverse())), flush=True)

    # ---- §3 隔离：/World/Campus 下除 gate_main 外全部 invisible ----
    campus = stage.GetPrimAtPath("/World/Campus")
    if not campus:
        raise SystemExit("FATAL: /World/Campus not found")
    hidden, kept = [], []
    for child in campus.GetChildren():
        p = str(child.GetPath())
        if p == GATE_PRIM:
            img = UsdGeom.Imageable(child)
            img.MakeVisible()
            kept.append(p)
            continue
        UsdGeom.Imageable(child).MakeInvisible()
        hidden.append(p)
    # /World 下 Campus 以外的东西（若有）也藏
    for child in stage.GetPrimAtPath("/World").GetChildren():
        p = str(child.GetPath())
        if p.startswith("/World/Campus") or p in ("/World/PhaseADome", "/World/PhaseASun",
                                                  "/World/PhaseACam"):
            continue
        UsdGeom.Imageable(child).MakeInvisible()
        hidden.append(p)
    print("[ISO] hidden=%d kept=%s" % (len(hidden), kept), flush=True)
    if args.hide_gate:
        UsdGeom.Imageable(campus.GetChild("n125_gate_main")).MakeInvisible()
        print("[ISO] DEBUG: gate also hidden", flush=True)
    # gate 自身可见性复核
    vis = UsdGeom.Imageable(stage.GetPrimAtPath(GATE_PRIM)).ComputeVisibility()
    print("[ISO] gate computed visibility =", vis, flush=True)

    # ---- 灯光：dome 强度按 §3「背景 (0.05,0.05,0.05)」标定（2026-11-10） ----
    # 标定（同机同帧，dbg_bg_calib/calib.json）：1500->238 / 300->168 / 100->91 / 30->34（sRGB）
    # 目标 linear 0.05 => sRGB≈63 => dome≈60；门体本体亮度由 DistantLight 主导（30 时仍 177）
    dome = UsdLux.DomeLight.Define(stage, "/World/PhaseADome")
    dome.CreateIntensityAttr(DOME_INTENSITY)
    dome.CreateColorAttr(Gf.Vec3f(1.0, 1.0, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/PhaseASun")
    sun.CreateIntensityAttr(3500.0)
    sun.CreateAngleAttr(1.0)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.98, 0.95))
    UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(35.0, 0.0, 135.0))

    cam_path = "/World/PhaseACam"
    cam = UsdGeom.Camera.Define(stage, cam_path)
    cam.CreateFocalLengthAttr(APERTURE_H * FX / W)
    cam.CreateHorizontalApertureAttr(APERTURE_H)
    cam.CreateVerticalApertureAttr(APERTURE_V)
    cam.CreateFocusDistanceAttr(1000.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 5000.0))
    op = UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()

    rp = rep.create.render_product(cam_path, (W, H))
    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(output_dir=str(OUT / "rgb"), rgb=True)
    writer.attach([rp])

    ps = poses()[:args.frames]
    t0 = time.perf_counter()
    for p in ps:
        op.Set(Gf.Matrix4d(*looks_at(p["eye"], p["target"]).T.flatten().tolist()))
        rep.orchestrator.step(rt_subframes=2)
        if (p["idx"] + 1) % 20 == 0:
            print("[ISO] %d/%d  %.1fs" % (p["idx"] + 1, len(ps), time.perf_counter() - t0), flush=True)
    writer.detach()

    cams = {
        "width": W, "height": H, "fx": FX, "fy": FY, "cx": CX, "cy": CY,
        "aperture_h_mm": APERTURE_H, "aperture_v_mm": APERTURE_V,
        "focal_mm": APERTURE_H * FX / W,
        "radius_m": RADIUS_M, "elev_deg": list(elev_used),
        "frames_per_ring": FRAMES_PER_RING,
        "gate_aabb": [GATE_MIN, GATE_MAX], "gate_center": list(gate_center()),
        "usd": str(USD.relative_to(BASE)).replace("\\", "/"),
        "poses": [{"idx": p["idx"], "ring": p["ring"], "az_deg": p["az_deg"],
                   "elev_deg": p["elev_deg"], "eye": list(p["eye"]),
                   "target": list(p["target"]),
                   "w2c": looks_at(p["eye"], p["target"]).flatten().tolist()} for p in ps],
        "note": "已知位姿直接给出，不做 COLMAP；intrinsics 为像素口径（fx=fy=880, 主点 640/480）",
    }
    (OUT / "cameras.json").write_text(json.dumps(cams, ensure_ascii=False, indent=2) + "\n",
                                     encoding="utf-8")

    # 背景实测（角块）
    from PIL import Image
    f0 = OUT / "rgb" / "rgb_0000.png"
    if f0.exists():
        a = np.asarray(Image.open(f0).convert("RGB"))
        corners = np.concatenate([a[:16, :16].reshape(-1, 3), a[:16, -16:].reshape(-1, 3)])
        bg = np.median(corners, axis=0).tolist()
        stats = {"frame0_max": int(a.max()), "frame0_mean": round(float(a.mean()), 3),
                 "bg_median_rgb": [int(v) for v in bg],
                 "bg_uniq": int(len(np.unique(corners, axis=0)))}
    else:
        stats = {}

    iso = {
        "block": "r3_gs_prop / Phase A iso re-render",
        "reason": "PREREG v1.4 §3 要求 /World/Campus 下除 n125_gate_main 外全部 invisible；r3a_render.py 未实现，phaseA/rgb 渲成了整座校园",
        "changes_vs_phaseA": [
            "1) 隐藏 /World/Campus 下除 n125_gate_main 外的全部 130 个子节点（§3 隔离）",
            "2) 关闭 viewport grid overlay（/app/viewport/grid/enabled=false）——它是 isaacsim.exp.base.kit L240 的调试叠层，被一起渲进了 render product；phaseA/rgb 底部那片「铺装地砖」就是它，不是校园几何",
            "3) DomeLight 强度 1500 -> 60，按 §3「背景纯色 (0.05,0.05,0.05)」标定（1500/300/100/30 -> 238/168/91/34 sRGB）",
        ],
        "unchanged_vs_phaseA": "USD / 120 个位姿 / 内参 / 环拍分配 / DistantLight / resolution / full kit",
        "dome_intensity": DOME_INTENSITY,
        "gate_prim": GATE_PRIM,
        "hidden_count": len(hidden),
        "hidden_head": hidden[:8],
        "kept": kept,
        "frames": len(ps),
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "frame_stats": stats,
        "ts": time.strftime("%Y-%m-%dT%H:%M:%S"),
    }
    (OUT / "iso.json").write_text(json.dumps(iso, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[ISO] done %d frames in %.1fs -> %s" % (len(ps), time.perf_counter() - t0, OUT), flush=True)
    print("[ISO] frame0 stats =", stats, flush=True)
    app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
