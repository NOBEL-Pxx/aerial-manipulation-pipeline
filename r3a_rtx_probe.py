# -*- coding: utf-8 -*-
"""诊断：Isaac Sim 6.2 headless 下 RTX 是否只渲出第一帧（相机不动）。

判据：连渲 5 帧、相机不动，逐帧 max/mean；若只有第 1 帧非黑，问题在管线而非相机移动。
"""
import numpy as np

EXPERIENCE = (r"D:\Software\Miniconda3\envs\vla\Lib\site-packages\isaacsim\apps"
              r"\isaacsim.exp.full.kit")
USD = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_glb_enu\glb_yuzhong_zup.usda"

from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "width": 640, "height": 480,
                     "renderer": "RayTracedLighting", "anti_aliasing": 0},
                    experience=EXPERIENCE)

import omni.usd
import omni.replicator.core as rep
from pxr import Gf, UsdGeom, UsdLux

omni.usd.get_context().open_stage(USD)
for _ in range(60):
    app.update()
stage = omni.usd.get_context().get_stage()

dome = UsdLux.DomeLight.Define(stage, "/World/ProbeDome")
dome.CreateIntensityAttr(1500.0)
sun = UsdLux.DistantLight.Define(stage, "/World/ProbeSun")
sun.CreateIntensityAttr(3500.0)

cam = UsdGeom.Camera.Define(stage, "/World/ProbeCam")
cam.CreateFocalLengthAttr(24.75)
cam.CreateHorizontalApertureAttr(36.0)
cam.CreateVerticalApertureAttr(27.0)
cam.CreateClippingRangeAttr(Gf.Vec2f(0.1, 5000.0))
xf = UsdGeom.Xformable(cam.GetPrim())
op = xf.AddTransformOp()
M = Gf.Matrix4d(1.0, 0.0, 0.0, 0.0,
                0.0, 0.0, -1.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                951.0, -124.0, 8.0, 1.0)   # 站在 +x 侧看 -x（近似第一圈方位）
op.Set(M)

rp = rep.create.render_product("/World/ProbeCam", (640, 480))
ann = rep.annotators.get("rgb")
ann.attach(rp)

for i in range(5):
    app.update()
    rep.orchestrator.step(rt_subframes=1)
    try:
        data = ann.get_data()
        a = np.asarray(data)
        if a.ndim == 3:
            a = a[..., :3]
        print("[PROBE] frame %d shape=%s max=%d mean=%.3f" % (i, a.shape, int(a.max()), float(a.mean())), flush=True)
    except Exception as e:      # noqa: BLE001
        print("[PROBE] frame %d read error: %r" % (i, e), flush=True)

app.close()
