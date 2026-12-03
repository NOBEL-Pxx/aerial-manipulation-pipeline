# -*- coding: utf-8 -*-
"""诊断 2：相机矩阵是否该转置（USD/Gf 行向量约定）。

同一 eye/target，渲两帧：(A) 直接传 c2w；(B) 传 c2w 的转置。
判据：若 (B) 出现明显地面/门体结构（非单一背景色），则原脚本的 op.Set 传法错误。
"""
import numpy as np

EXPERIENCE = (r"D:\Software\Miniconda3\envs\vla\Lib\site-packages\isaacsim\apps"
              r"\isaacsim.exp.full.kit")
USD = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_glb_enu\glb_yuzhong_zup.usda"
OUT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_gs_prop\probe2"

eye = (951.0, -124.0, 8.0)
target = (912.0, -124.25, 2.5)


def c2w(eye, target):
    e = np.asarray(eye, dtype=float)
    t = np.asarray(target, dtype=float)
    f = t - e
    f /= np.linalg.norm(f)
    up = np.array([0.0, 0.0, 1.0])
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    m = np.eye(4)
    m[0:3, 0] = r
    m[0:3, 1] = u
    m[0:3, 2] = -f
    m[0:3, 3] = e
    return m


from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "width": 640, "height": 480,
                     "renderer": "RayTracedLighting", "anti_aliasing": 0},
                    experience=EXPERIENCE)

import os
import omni.usd
import omni.replicator.core as rep
from PIL import Image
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

rp = rep.create.render_product("/World/ProbeCam", (640, 480))
ann = rep.annotators.get("rgb")
ann.attach(rp)

os.makedirs(OUT, exist_ok=True)
M = c2w(eye, target)
for name, mat in (("A_direct", M), ("B_transposed", M.T)):
    op.Set(Gf.Matrix4d(*mat.flatten().tolist()))
    app.update()
    rep.orchestrator.step(rt_subframes=2)
    img = np.asarray(ann.get_data())
    if img.ndim == 3:
        img = img[..., :3]
    Image.fromarray(img.astype(np.uint8)).save(os.path.join(OUT, name + ".png"))
    print("[P2] %-12s max=%d mean=%.2f uniq=%d" % (name, int(img.max()), float(img.mean()),
                                                   int(np.unique(img).size)), flush=True)

app.close()
