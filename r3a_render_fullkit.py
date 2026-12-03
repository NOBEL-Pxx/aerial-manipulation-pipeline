# -*- coding: utf-8 -*-
"""阶段 3A · Phase A：gate_main 环拍渲染 120 帧 + cameras.json。

配置按 PREREG v1.4 §3 写死：
  USD   = results/r3_glb_enu/glb_yuzhong_zup.usda（Z-up，米制）
  相机  = 1280x960，fx=fy=880 px，主点 (640,480)
  环拍  = 3 圈 x 40 帧 = 120 帧，半径 R=40 m，仰角 8° / 18° / 30°
  目标  = gate_main 几何中心（USD 里 translate (912,-124,0)，extent (-2.5,-41,0)..(2.5,40.5,5)）
  不做 COLMAP：位姿全部直接写进 cameras.json。

用法：
  python r3a_render.py --frames 1     # 冒烟：只渲 1 帧
  python r3a_render.py               # 渲满 120 帧
"""
import argparse
import json
import math
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent
USD = BASE / "results" / "r3_glb_enu" / "glb_yuzhong_zup.usda"
OUT = BASE / "results" / "r3_gs_prop" / "phaseA_fullkit_test"

# 2026-11-10 (Chief): full app 才带 RTX 管线；base.python.kit 渲出全零缓冲
EXPERIENCE = (r"D:\Software\Miniconda3\envs\vla\Lib\site-packages\isaacsim\apps"
              r"\isaacsim.exp.full.kit")

W, H = 1280, 960
FX = FY = 880.0
CX, CY = 640.0, 480.0
RADIUS_M = 40.0
ELEV_DEG = (8.0, 18.0, 30.0)
FRAMES_PER_RING = 40
APERTURE_H, APERTURE_V = 36.0, 27.0

# gate_main 世界 AABB（Z-up）
GATE_MIN = (909.5, -165.0, 0.0)
GATE_MAX = (914.5, -83.5, 5.0)


def gate_center():
    return tuple((a + b) / 2.0 for a, b in zip(GATE_MIN, GATE_MAX))


def looks_at(eye, target):
    """返回 USD 相机世界矩阵（相机看向 -Z，+Y 上）。"""
    import numpy as np
    e = np.asarray(eye, dtype=float)
    t = np.asarray(target, dtype=float)
    f = t - e
    f /= np.linalg.norm(f)                     # forward
    up = np.array([0.0, 0.0, 1.0])             # Z-up 世界
    r = np.cross(f, up)
    if np.linalg.norm(r) < 1e-9:
        up = np.array([0.0, 1.0, 0.0])
        r = np.cross(f, up)
    r /= np.linalg.norm(r)                     # right
    u = np.cross(r, f)                         # up'
    # 相机坐标系：X=r, Y=u, -Z=f  →  Z=-f
    m = np.eye(4)
    m[0:3, 0] = r
    m[0:3, 1] = u
    m[0:3, 2] = -f
    m[0:3, 3] = e
    return m


def poses():
    c = gate_center()
    out = []
    for ring, el in enumerate(ELEV_DEG):
        e = math.radians(el)
        for k in range(FRAMES_PER_RING):
            az = 2.0 * math.pi * k / FRAMES_PER_RING
            eye = (c[0] + RADIUS_M * math.cos(e) * math.cos(az),
                   c[1] + RADIUS_M * math.cos(e) * math.sin(az),
                   c[2] + RADIUS_M * math.sin(e))
            out.append({"idx": len(out), "ring": ring, "az_deg": math.degrees(az),
                        "elev_deg": el, "eye": eye, "target": c})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=FRAMES_PER_RING * len(ELEV_DEG))
    ap.add_argument("--debug", action="store_true")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "rgb").mkdir(exist_ok=True)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True, "width": W, "height": H,
                         "renderer": "RayTracedLighting",
                         "anti_aliasing": 0}, experience=EXPERIENCE)

    import numpy as np
    import omni.usd
    import omni.replicator.core as rep
    from pxr import Gf, UsdGeom

    omni.usd.get_context().open_stage(str(USD))
    for _ in range(120):
        app.update()
    stage = omni.usd.get_context().get_stage()
    print("[A] stage opened, prims =", len(list(stage.Traverse())), flush=True)

    # GLB→USD 不带光源，必须补灯，否则 displayColor 渲成全黑
    from pxr import UsdLux
    dome = UsdLux.DomeLight.Define(stage, "/World/PhaseADome")
    dome.CreateIntensityAttr(1500.0)
    dome.CreateColorAttr(Gf.Vec3f(1.0, 1.0, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/PhaseASun")
    sun.CreateIntensityAttr(3500.0)
    sun.CreateAngleAttr(1.0)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.98, 0.95))
    sun_xf = UsdGeom.Xformable(sun.GetPrim())
    sun_op = sun_xf.AddRotateXYZOp()
    sun_op.Set(Gf.Vec3f(35.0, 0.0, 135.0))      # 从东南上方打光，照亮门正面
    print("[A] lights added: Dome + Distant", flush=True)

    cam_path = "/World/PhaseACam"
    cam = UsdGeom.Camera.Define(stage, cam_path)
    cam.CreateFocalLengthAttr(APERTURE_H * FX / W)      # 24.75 mm
    cam.CreateHorizontalApertureAttr(APERTURE_H)
    cam.CreateVerticalApertureAttr(APERTURE_V)
    cam.CreateFocusDistanceAttr(1000.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 5000.0))
    xf = UsdGeom.Xformable(cam.GetPrim())
    op = xf.AddTransformOp()

    rp = rep.create.render_product(cam_path, (W, H))
    ann = rep.annotators.get("rgb")
    ann.attach(rp)

    ps = poses()[:args.frames]
    if args.debug:
        from pxr import Usd
        md = stage.GetMetadata("metersPerUnit")
        up = stage.GetMetadata("upAxis")
        root = stage.GetPrimAtPath("/World")
        if not root:
            root = [p for p in stage.GetPseudoRoot().GetChildren()][0]
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        rng = bb.ComputeWorldBound(root).ComputeAlignedRange()
        print("[DBG] metersPerUnit=%s upAxis=%s root=%s n_root_prims=%d"
              % (md, up, root.GetPath(), len(stage.GetPseudoRoot().GetChildren())), flush=True)
        print("[DBG] root AABB min=%s max=%s" % (tuple(rng.GetMin()), tuple(rng.GetMax())), flush=True)
        print("[DBG] gate target=%s  png0 eye=%s" % (gate_center(), poses()[0]["eye"]), flush=True)
        # 俯视全景一张
        ov = {"idx": -1, "ring": -1, "az_deg": 0.0, "elev_deg": 90.0,
              "eye": (912.0, -124.0, 400.0), "target": (912.0, -124.0, 0.0)}
        op.Set(Gf.Matrix4d(*looks_at(ov["eye"], ov["target"]).flatten().tolist()))
        rep.orchestrator.step(rt_subframes=1)
        return 0
    t0 = time.perf_counter()
    metas = []
    from PIL import Image
    for p in ps:
        op.Set(Gf.Matrix4d(*looks_at(p["eye"], p["target"]).flatten().tolist()))
        app.update()
        rep.orchestrator.step(rt_subframes=2)
        img = np.asarray(ann.get_data())
        if img.ndim == 3:
            img = img[..., :3]
        Image.fromarray(img.astype(np.uint8)).save(
            OUT / "rgb" / ("rgb_%04d.png" % p["idx"]))
        metas.append(p)
        if (p["idx"] + 1) % 10 == 0:
            print("[A] %d/%d  %.1fs" % (p["idx"] + 1, len(ps), time.perf_counter() - t0), flush=True)
    writer.detach()

    cams = {
        "width": W, "height": H, "fx": FX, "fy": FY, "cx": CX, "cy": CY,
        "aperture_h_mm": APERTURE_H, "aperture_v_mm": APERTURE_V,
        "focal_mm": APERTURE_H * FX / W,
        "radius_m": RADIUS_M, "elev_deg": list(ELEV_DEG),
        "frames_per_ring": FRAMES_PER_RING,
        "gate_aabb": [GATE_MIN, GATE_MAX], "gate_center": list(gate_center()),
        "usd": str(USD.relative_to(BASE)).replace("\\", "/"),
        "poses": [{"idx": p["idx"], "ring": p["ring"], "az_deg": p["az_deg"],
                   "elev_deg": p["elev_deg"], "eye": list(p["eye"]),
                   "target": list(p["target"]),
                   "w2c": looks_at(p["eye"], p["target"]).flatten().tolist()} for p in metas],
        "note": "已知位姿直接给出，不做 COLMAP；intrinsics 为像素口径（fx=fy=880, 主点 640/480）",
    }
    (OUT / "cameras.json").write_text(json.dumps(cams, ensure_ascii=False, indent=2) + "\n",
                                     encoding="utf-8")
    print("[A] rendered %d frames in %.1fs -> %s" % (len(metas), time.perf_counter() - t0, OUT))
    app.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
