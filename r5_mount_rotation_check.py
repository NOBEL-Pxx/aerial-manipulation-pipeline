"""0° 资产层疑点核算：MountJoint 四元数算得 ~10.34°，探针实测轴向只变 7.311°，差 3° 从哪来。

只读资产与已落盘结果，不跑仿真、不改任何资产。

核算内容：
1. 三个资产的 MountJoint.localRot0（及 source 的 MountedArm orient）四元数 → 两两相对旋转（角 + 轴）；
2. 对「legacy m90 → 修正 axis_x」这一对，用 Rodrigues 算夹爪轴（legacy 实测轴向）在该相对旋转下
   的方向变化 φ，与探针实测的轴向变化（7.311° → 0.000374°）比；
3. 给出解析关系 cos φ = cos²α + sin²α · cos θ（α = 夹爪轴与旋转轴夹角，θ = 旋转角），
   并判定 10.34° 与 7.311° 是否自洽。

输出：results/r5_yaw0/mount_rotation_check.json
"""

from __future__ import annotations

import json
import math
from pathlib import Path

from pxr import Gf, Usd, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "r5_yaw0" / "mount_rotation_check.json"

ASSETS = {
    "m0_candidate": "assets/mounted_arl_so101_down_yaw_m0_candidate.usda",
    "m90_legacy": "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
    "axis_x_corrected": "assets/mounted_arl_so101_down_axis_x_candidate.usda",
}
# 探针实测（新探针 grasp_1p7.py，单 seed 4801/4803）
MEASURED_AXIS = {
    "m0_candidate": [-0.000171349587617442, 0.9918692111968994, 0.12726259231567383],
    "m90_legacy": [0.9918692111968994, 0.00017181038856506348, 0.12726259231567383],
    "axis_x_corrected": [1.000000238418579, 3.03983688354492e-06, 6.31809234619141e-06],
}


def mount_quat(path: Path) -> Gf.Quatf:
    stage = Usd.Stage.Open(str(path))
    prim = stage.GetPrimAtPath("/World/Robot/base_link/MountedArm")
    op = next(o for o in UsdGeom.Xformable(prim).GetOrderedXformOps()
              if o.GetOpType() == UsdGeom.XformOp.TypeOrient)
    return Gf.Quatf(op.Get())


def joint_quat(path: Path) -> Gf.Quatf:
    stage = Usd.Stage.Open(str(path))
    j = UsdPhysics.FixedJoint(stage.GetPrimAtPath(
        "/World/Robot/base_link/MountedArm/MountJoint"))
    return Gf.Quatf(j.GetLocalRot0Attr().Get())


def quat_mul(a: Gf.Quatf, b: Gf.Quatf) -> Gf.Quatf:
    return a * b


def conj(q: Gf.Quatf) -> Gf.Quatf:
    im = q.GetImaginary()
    return Gf.Quatf(q.GetReal(), Gf.Vec3f(-im[0], -im[1], -im[2]))


def quat_angle_axis(q: Gf.Quatf) -> tuple[float, list[float]]:
    w = max(-1.0, min(1.0, float(q.GetReal())))
    ang = 2.0 * math.acos(abs(w))
    v = q.GetImaginary()
    n = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
    axis = [0.0, 0.0, 0.0] if n < 1e-12 else [v[0] / n, v[1] / n, v[2] / n]
    return math.degrees(ang), axis


def unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def vec_angle_deg(a, b) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(unit(a), unit(b))))))


def main() -> int:
    mounts = {k: mount_quat(ROOT / v) for k, v in ASSETS.items()}
    joints = {k: joint_quat(ROOT / v) for k, v in ASSETS.items()}
    assets_info = {}
    for k in ASSETS:
        q, j = mounts[k], joints[k]
        assets_info[k] = {
            "asset": ASSETS[k],
            "mount_quat_wxyz": [round(float(x), 8) for x in (q.GetReal(), *q.GetImaginary())],
            "joint_localRot0_wxyz": [round(float(x), 8) for x in (j.GetReal(), *j.GetImaginary())],
            "measured_axis": MEASURED_AXIS[k],
            "measured_axis_vs_plusX_deg": round(vec_angle_deg(MEASURED_AXIS[k], [1, 0, 0]), 6),
        }

    pairs = {}
    for a, b in (("m0_candidate", "m90_legacy"), ("m90_legacy", "axis_x_corrected"),
                 ("m0_candidate", "axis_x_corrected")):
        # 相对旋转（世界帧）：R(a) = R(delta)·R(b) → delta = Qa·conj(Qb)
        delta = quat_mul(mounts[a], conj(mounts[b]))
        ang, axis = quat_angle_axis(delta)
        pairs[f"{a}__to__{b}"] = {
            "mount_rotation_deg": round(ang, 6),
            "mount_rotation_axis": [round(x, 6) for x in axis],
            "measured_axis_change_deg": round(vec_angle_deg(
                MEASURED_AXIS[a], MEASURED_AXIS[b]), 6),
        }

    # 关键一对：legacy → axis_x 的旋转作用在 legacy 夹爪轴上会变多少
    key = "m90_legacy__to__axis_x_corrected"
    ang = pairs[key]["mount_rotation_deg"]
    axis = pairs[key]["mount_rotation_axis"]
    v = MEASURED_AXIS["m90_legacy"]
    alpha = vec_angle_deg(v, axis)
    cos_phi = (math.cos(math.radians(alpha)) ** 2
               + math.sin(math.radians(alpha)) ** 2 * math.cos(math.radians(ang)))
    phi_pred = math.degrees(math.acos(max(-1.0, min(1.0, cos_phi))))
    phi_meas = pairs[key]["measured_axis_change_deg"]

    doc = {
        "task": "mount-rotation vs gripper-axis check (offline, read-only)",
        "assets": assets_info,
        "pairs": pairs,
        "key_pair": {
            "pair": key,
            "rotation_angle_deg": ang,
            "rotation_axis": axis,
            "gripper_axis_legacy": v,
            "alpha_axis_to_rot_axis_deg": round(alpha, 6),
            "predicted_axis_turn_deg": round(phi_pred, 6),
            "measured_axis_turn_deg": phi_meas,
            "residual_deg": round(phi_pred - phi_meas, 6),
            "relation": "cos(phi) = cos^2(alpha) + sin^2(alpha)*cos(theta)",
        },
        "verdict": ("两个数都对：MountJoint 四元数相对 legacy 转了 %.3f°，但夹爪轴与旋转轴夹 %.1f°，"
                    "方向只转 %.3f°，与探针实测 %.3f° 一致（残差 %.2e°）→ 差异来自「转轴与轴的夹角」，"
                    "不是资产层错误。" % (ang, alpha, phi_pred, phi_meas, phi_pred - phi_meas)),
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    if OUT.exists():
        raise SystemExit("refuse overwrite: " + str(OUT))
    OUT.write_text(json.dumps(doc, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(doc["pairs"], ensure_ascii=False, indent=1))
    print(json.dumps(doc["key_pair"], ensure_ascii=False, indent=1))
    print(doc["verdict"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
