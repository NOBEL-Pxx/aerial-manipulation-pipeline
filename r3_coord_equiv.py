"""阶段 B · 两侧坐标/前向公约的数值等价性验证（只读，不启 Isaac、不碰任何已签产物）.

验证两件事：
A. 投影等价：同一 ENU 点 + 同一物理相机位姿，用 three.js 的 (E,U,−N) 世界与
   Unity 的 (E,U,N) 世界分别投影，像坐标应一致（两侧都按各自引擎的针孔模型）。
B. 姿态等价：同一 ENU 四元数，three 侧 R' = M R Mᵀ；Unity 侧 forward/up 镜像 +
   LookRotation。把两边局部轴都映回 ENU，应重合。

输出 results/r3_frontend_verify/coord_equiv.json。

用法::
    python r3_coord_equiv.py [--out results/r3_frontend_verify/coord_equiv.json] [--n 2000]
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path

import numpy as np

W, H = 1280, 720
FOV_DEG = 55.0
ASPECT = W / H
TAN = math.tan(math.radians(FOV_DEG) / 2.0)

# ENU -> three：M；ENU -> Unity（数值映射）：P（det=-1）
M = np.array([[1.0, 0.0, 0.0],
              [0.0, 0.0, 1.0],
              [0.0, -1.0, 0.0]])
P = np.array([[1.0, 0.0, 0.0],
              [0.0, 0.0, 1.0],
              [0.0, 1.0, 0.0]])


def quat_to_R(qwxyz: list[float]) -> np.ndarray:
    w, x, y, z = qwxyz
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def look_basis_three(eye: np.ndarray, target: np.ndarray, up: np.ndarray):
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return r, u, f


def look_basis_unity(eye: np.ndarray, target: np.ndarray, up: np.ndarray):
    # Unity Quaternion.LookRotation: z=forward; x=normalize(cross(up,z)); y=cross(z,x)
    z = target - eye
    z /= np.linalg.norm(z)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return x, y, z


def project_px(point: np.ndarray, eye: np.ndarray, right: np.ndarray, up: np.ndarray, fwd: np.ndarray):
    d = point - eye
    depth = float(np.dot(d, fwd))
    if depth <= 1e-9:
        return None
    nx = (float(np.dot(d, right)) / depth) / (TAN * ASPECT)
    ny = (float(np.dot(d, up)) / depth) / TAN
    return ((nx * 0.5 + 0.5) * W, (0.5 - ny * 0.5) * H)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent /
                                        "results" / "r3_frontend_verify" / "coord_equiv.json"))
    ap.add_argument("--n", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=20261108)
    args = ap.parse_args()

    rng = random.Random(args.seed)

    # ---------- A. 投影等价 ----------
    pix_err = []
    worst = None
    for _ in range(args.n):
        # 随机相机：站在随机 ENU 位，看向随机目标
        eye_e = np.array([rng.uniform(-20, 20), rng.uniform(-20, 20), rng.uniform(0.3, 12.0)])
        tgt_e = np.array([rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(0.0, 3.0)])
        if np.linalg.norm(tgt_e - eye_e) < 0.5:
            continue
        # 随机物点（在相机前方不远处）
        f_e = (tgt_e - eye_e) / np.linalg.norm(tgt_e - eye_e)
        p_e = eye_e + f_e * rng.uniform(1.0, 30.0) + np.array(
            [rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(-2, 2)])

        up_e = np.array([0.0, 0.0, 1.0])
        px3 = project_px(M @ p_e, M @ eye_e, *look_basis_three(M @ eye_e, M @ tgt_e, M @ up_e))
        pxu = project_px(P @ p_e, P @ eye_e, *look_basis_unity(P @ eye_e, P @ tgt_e, P @ up_e))
        if px3 is None or pxu is None:
            continue
        d = math.dist(px3, pxu)
        pix_err.append(d)
        if worst is None or d > worst["diff_px"]:
            worst = {"eye_enu": eye_e.tolist(), "target_enu": tgt_e.tolist(),
                     "point_enu": p_e.tolist(), "three_px": px3, "unity_px": pxu, "diff_px": d}

    # ---------- B. 姿态等价 ----------
    att_err = []
    worst_att = None
    for _ in range(args.n):
        # 随机姿态：偏航任意，俯仰/滚转 ±35°（飞行典型包线）
        yaw = rng.uniform(-math.pi, math.pi)
        pitch = rng.uniform(-0.61, 0.61)
        roll = rng.uniform(-0.61, 0.61)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        q = [cy * cp * cr + sy * sp * sr,
             cy * cp * sr - sy * sp * cr,
             cy * sp * cr + sy * cp * sr,
             sy * cp * cr - cy * sp * sr]
        R = quat_to_R(q)

        # three：R3 = M R Mᵀ。three 模型的局部轴约定（viewer.js 几何）= X 前、Y 上、Z 右，
        # 即局部 (X,Y,Z) 对应机体 (前, 上, 右) = ENU (X, Z, -Y)。
        R3 = M @ R @ M.T
        axes_three_enu = [M.T @ R3[:, 0], M.T @ R3[:, 1], M.T @ R3[:, 2]]

        # Unity：forward/up 镜像 + LookRotation，列 = [x,y,z]
        f_u = P @ (R @ np.array([1.0, 0.0, 0.0]))   # 机体 +X（Isaac 前向）
        u_u = P @ (R @ np.array([0.0, 0.0, 1.0]))   # 机体 +Z（ENU 天向）
        f_u /= np.linalg.norm(f_u)
        u_u /= np.linalg.norm(u_u)
        if abs(float(np.dot(f_u, u_u))) > 0.995:
            continue  # 与脚本同样的退化保护，不在本验证里制造假失败
        z = f_u
        x = np.cross(u_u, z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        # Unity 模型局部轴约定 = X 右、Y 上、Z 前（左手系）
        axes_unity_enu = [P.T @ x, P.T @ y, P.T @ z]

        # 语义轴配对：three(前,上,右) = (轴0,轴1,轴2)；Unity(右,上,前) = (轴0,轴1,轴2)
        pairs = [(0, 2, "forward"), (1, 1, "up"), (2, 0, "right")]
        expect = [R @ np.array([1.0, 0.0, 0.0]),
                  R @ np.array([0.0, 0.0, 1.0]),
                  -R @ np.array([0.0, 1.0, 0.0])]
        errs = []
        for (i3, iu, name), e in zip(pairs, expect):
            a, b = axes_three_enu[i3], axes_unity_enu[iu]
            # 同时核对「两侧都等于应有的 ENU 方向」
            errs.append(max(
                math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(a, b)))))),
                math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(a, e)))))),
                math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(b, e)))))),
            ))
        err = max(errs)
        att_err.append(err)
        if worst_att is None or err > worst_att["max_axis_err_deg"]:
            worst_att = {"quat_wxyz": q, "max_axis_err_deg": err,
                         "per_semantic_axis_deg": errs,
                         "axes": ["forward", "up", "right"]}

    res = {
        "task": "stage B coordinate/forward convention equivalence (three.js vs Unity)",
        "seed": args.seed,
        "camera": {"fov_deg": FOV_DEG, "aspect": ASPECT, "width": W, "height": H,
                   "near": 0.05, "far": 6000},
        "maps": {
            "enu_to_three": M.tolist(),
            "enu_to_unity": P.tolist(),
            "note": "three: p=(E,U,-N); Unity: p=(E,U,N)；det(M)=+1, det(P)=-1（引擎手性不同）",
        },
        "projection_equivalence": {
            "n": len(pix_err),
            "max_px_diff": max(pix_err) if pix_err else None,
            "mean_px_diff": float(np.mean(pix_err)) if pix_err else None,
            "worst": worst,
            "decision": bool(pix_err and max(pix_err) < 1e-6),
        },
        "attitude_equivalence": {
            "n": len(att_err),
            "max_axis_err_deg": max(att_err) if att_err else None,
            "mean_axis_err_deg": float(np.mean(att_err)) if att_err else None,
            "worst": worst_att,
            "decision": bool(att_err and max(att_err) < 1e-4),
            "note": "统一四元数 → three R3=M R Mᵀ / Unity forward+up+LookRotation；局部轴映回 ENU 比较",
        },
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"projection_max_px": res["projection_equivalence"]["max_px_diff"],
                      "projection_ok": res["projection_equivalence"]["decision"],
                      "attitude_max_deg": res["attitude_equivalence"]["max_axis_err_deg"],
                      "attitude_ok": res["attitude_equivalence"]["decision"]},
                     ensure_ascii=False))
    print(f"[coord] -> {out}")
    return 0 if (res["projection_equivalence"]["decision"] and
                 res["attitude_equivalence"]["decision"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
