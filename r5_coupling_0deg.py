# -*- coding: utf-8 -*-
"""r5_coupling_0deg.py -- 0° 耦合通道重标定：旋转复用 vs 重辨识（protocol 先行）

steps（--step <name>）：
  rep90    90° 复拟合（E2 seeds 1106/1107, configs 0-39，与 build_graph_ff_edges.py 同口径）
           + 与冻结 graph_ff_edges.npz 等价性检查 + 物理块 W90_com/W90_tau
  rotate   从两资产 usda 解析 MountJoint 四元数得 R_quat；用 Monitor 探针轴得 R_probe；
           计算旋转预测 W0_pred（com/tau 两块）
  ols90    几何对照：E2 factual 状态逐帧 Δcom=W·Δq 最小二乘 → W90_ols + R²
  collect  0° 干预语料采集（smoke 或全量，见 --seeds/--configs/--smoke）
  ident0   0° 语料同估计器重辨识 → W0_phys（com/tau 块 + sd）
  compare  指标 + 判定 → result.json
"""
import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
OUT = ROOT / "results" / "r5_coupling_0deg"
E2 = ROOT / "results" / "causal_yaw90_e2"
FROZEN = ROOT / "results" / "w5_table1_ff" / "graph_ff_edges.npz"
ASSET_90 = ROOT / "assets" / "mounted_arl_so101_down_yaw_m90_candidate.usda"
ASSET_0 = ROOT / "assets" / "mounted_arl_so101_down_axis_x_candidate.usda"
CORE = Path(r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(CORE))

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
JOINTS = list(range(6))
COM = [18, 19, 20]
TAU = [21, 22, 23]


def load_e2(seeds=(1106, 1107), configs=range(40)):
    wins, deltas = [], []
    for s in seeds:
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        post = torch.from_numpy(z["post"].astype(np.float64))
        fact = torch.from_numpy(z["factual"].astype(np.float64))
        meta = z["metadata"]
        sel = np.isin(meta[:, 0], list(configs))
        d = (post - fact)[sel]
        mu = d.mean(dim=(0, 1), keepdim=True)
        sd = d.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
        wins.append(((d - mu) / sd).unsqueeze(-1))
        deltas.append(d)
    w = torch.cat(wins, 0)
    full = torch.cat(deltas, 0).numpy().reshape(-1, 28)
    return w, full


def fit_g1(w):
    _, _, G0, G1 = estimate_corpus_base_matrices_control(
        w, channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    return G0.numpy(), G1.numpy()


def phys_blocks(G1, sd):
    sd_j, sd_c, sd_t = sd[JOINTS], sd[COM], sd[TAU]
    Wc = G1[np.ix_(JOINTS, COM)] * (sd_c[None, :] / sd_j[:, None])
    Wt = G1[np.ix_(JOINTS, TAU)] * (sd_t[None, :] / sd_j[:, None])
    return Wc, Wt, dict(sd_joint=sd_j, sd_com=sd_c, sd_tau=sd_t)


def quat_from_usda(path):
    txt = Path(path).read_text(encoding="utf-8")
    m = re.search(r"physics:localRot0\s*=\s*\(([^)]*)\)", txt)
    if not m:
        raise RuntimeError("localRot0 not found: " + str(path))
    v = [float(x) for x in m.group(1).split(",")]
    return np.array(v, dtype=np.float64)  # (w,x,y,z)


def rot_from_quat(q):
    w, x, y, z = q
    n = np.linalg.norm([w, x, y, z])
    w, x, y, z = w / n, x / n, y / n, z / n
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([[1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
                     [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
                     [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)]])


def angle_axis(R):
    tr = np.clip((np.trace(R) - 1) / 2, -1, 1)
    ang = np.degrees(np.arccos(tr))
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    n = np.linalg.norm(axis)
    return ang, (axis / n if n > 1e-12 else axis)


def probe_R():
    v90 = np.array([0.99187, 0.00017, 0.12726])
    v0 = np.array([1.0, 0.0, 0.0])
    v90 = v90 / np.linalg.norm(v90)
    v0 = v0 / np.linalg.norm(v0)
    c = np.dot(v90, v0)
    k = np.cross(v90, v0)
    kn = np.linalg.norm(k)
    ang = np.degrees(np.arccos(np.clip(c, -1, 1)))
    if kn > 1e-12:
        k = k / kn
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = np.eye(3) + np.sin(np.radians(ang)) * K + (1 - np.cos(np.radians(ang))) * (K @ K)
    else:
        R = np.eye(3)
    return R, ang, k


def ols_jac(delta, idx_j=JOINTS, idx_o=COM):
    """逐帧 Δcom = W·Δq 最小二乘（全部 trial 拼接）。"""
    n, t, m = delta.shape
    dq = np.diff(delta[:, :, idx_j], axis=1).reshape(-1, len(idx_j))
    do = np.diff(delta[:, :, idx_o], axis=1).reshape(-1, len(idx_o))
    W, *_ = np.linalg.lstsq(np.c_[dq, np.ones((dq.shape[0], 1))], do, rcond=None)
    pred = np.c_[dq, np.ones((dq.shape[0], 1))] @ W
    ss = np.sum((do - do.mean(0)) ** 2)
    r2 = 1 - np.sum((do - pred) ** 2) / max(ss, 1e-12)
    return W[:-1].T, float(r2)  # W[j, o]


def step_rep90():
    w, full = load_e2()
    G0, G1 = fit_g1(w)
    frozen = np.load(FROZEN)
    G1_f = frozen["G1"]
    maxdiff = float(np.abs(G1 - G1_f).max())
    print("### rep90 max|G1 - frozen| = %.3e" % maxdiff)
    sd = full.std(0).clip(1e-9)
    Wc, Wt, sds = phys_blocks(G1, sd)
    Wc0, Wt0, _ = phys_blocks(G0, sd)   # 同期 G0 物理块（几何参考，不进 gate）
    np.savez(OUT / "rep90.npz", G0=G0, G1=G1, W90_com=Wc, W90_tau=Wt,
             W90_com_g0=Wc0, W90_tau_g0=Wt0,
             sd_joint=sds["sd_joint"], sd_com=sds["sd_com"], sd_tau=sds["sd_tau"])
    print("### W90_com (m/rad, G1):\n", np.round(Wc, 6))
    print("### W90_tau (N/rad, G1):\n", np.round(Wt, 6))
    print("### W90_com_g0 (m/rad, contemporaneous):\n", np.round(Wc0, 6))
    json.dump(dict(max_diff_vs_frozen=maxdiff, equivalence=maxdiff < 1e-8),
              open(OUT / "rep90.json", "w", encoding="utf-8"), indent=2, ensure_ascii=False)
    return G0, G1, sd, Wc, Wt


def step_rotate(Wc, Wt):
    q90 = quat_from_usda(ASSET_90)
    q0 = quat_from_usda(ASSET_0)
    R90, R0 = rot_from_quat(q90), rot_from_quat(q0)
    R_quat = R0 @ R90.T
    ang_q, ax_q = angle_axis(R_quat)
    R_p, ang_p, ax_p = probe_R()
    print("### R_quat angle=%.3f deg axis=%s" % (ang_q, np.round(ax_q, 4)))
    print("### R_probe angle=%.3f deg axis=%s" % (ang_p, np.round(ax_p, 4)))
    pred = dict()
    for name, R in (("quat", R_quat), ("probe", R_p)):
        pred[name] = dict(W0_pred_com=(Wc @ R.T).round(10).tolist(),
                          W0_pred_tau=(Wt @ R.T).round(10).tolist())
    json.dump(dict(R_quat_angle_deg=ang_q, R_quat_axis=ax_q.tolist(),
                   R_probe_angle_deg=ang_p, R_probe_axis=ax_p.tolist(),
                   q90_asset=q90.tolist(), q0_asset=q0.tolist(), pred=pred),
              open(OUT / "rotate_pred.json", "w", encoding="utf-8"),
              indent=2, ensure_ascii=False)
    print("### W0_pred_com (quat):\n", np.round(Wc @ R_quat.T, 6))
    print("### W0_pred_tau (quat):\n", np.round(Wt @ R_quat.T, 6))
    return R_quat, R_p


def step_ols90():
    rows = []
    for s in (1106, 1107):
        z = np.load(E2 / ("seed_%d" % s) / "long_steps.npz")
        post = z["post"].astype(np.float64)
        fact = z["factual"].astype(np.float64)
        meta = z["metadata"]
        sel = np.isin(meta[:, 0], list(range(40)))
        d = (post - fact)[sel]          # 响应空间：与 G1 同口径
        W, r2 = ols_jac(d)
        rows.append((s, W, r2))
    Wc = np.mean([r[1] for r in rows], 0)
    r2s = [r[2] for r in rows]
    print("### OLS90 R2 per seed:", ["%.4f" % r for r in r2s])
    print("### W90_ols (m/rad):\n", np.round(Wc, 6))
    np.savez(OUT / "ols90.npz", W90_ols=Wc)
    json.dump(dict(r2_per_seed=r2s), open(OUT / "ols90.json", "w", encoding="utf-8"), indent=2)
    return Wc


def run_collect_cmd(seed, configs, outdir):
    cmd = [sys.executable, "-u", "-X", "utf8", str(ROOT / "teleop_m1.py"),
           "--headless", "--causal-e1", "--causal-configs", str(configs), "--causal-signed",
           "--causal-long-horizon", "60", "--causal-trajectory-test", "--causal-seed", str(seed),
           "--follower-asset", str(ASSET_0), "--causal-output", str(outdir), "--hold", "0"]
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / "command.json").write_text(json.dumps(cmd, ensure_ascii=False, indent=2),
                                         encoding="utf-8")
    with (outdir / "collection.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=str(ROOT), stdout=log, stderr=subprocess.STDOUT, timeout=1800)
    print(json.dumps(dict(seed=seed, exit=r.returncode)), flush=True)
    return r.returncode


def step_collect(seeds, configs, smoke):
    for s in seeds:
        base = OUT / ("smoke" if smoke else "corpus_0deg") / ("seed_%d" % s)
        rc = run_collect_cmd(s, configs, base)
        if rc != 0:
            print("### seed %d exit=%d" % (s, rc), flush=True)


def step_ident0():
    wins, full = [], []
    for s in (4805, 4806):
        p = OUT / "corpus_0deg" / ("seed_%d" % s) / "long_steps.npz"
        if not p.exists():
            raise RuntimeError("corpus missing: " + str(p))
        z = np.load(p)
        post = torch.from_numpy(z["post"].astype(np.float64))
        fact = torch.from_numpy(z["factual"].astype(np.float64))
        meta = z["metadata"]
        sel = np.isin(meta[:, 0], list(range(40)))
        d = (post - fact)[sel]
        mu = d.mean(dim=(0, 1), keepdim=True)
        sd = d.std(dim=(0, 1), keepdim=True).clamp(min=1e-9)
        wins.append(((d - mu) / sd).unsqueeze(-1))
        full.append(d)
    w = torch.cat(wins, 0)
    G0, G1 = fit_g1(w)
    sd = torch.cat(full, 0).numpy().reshape(-1, 28).std(0).clip(1e-9)
    Wc, Wt, sds = phys_blocks(G1, sd)
    np.savez(OUT / "ident0.npz", G0=G0, G1=G1, W0_com=Wc, W0_tau=Wt,
             sd_joint=sds["sd_joint"], sd_com=sds["sd_com"], sd_tau=sds["sd_tau"])
    # 几何对照（0° 干预响应逐帧 OLS，与 G1 同口径）
    rows = []
    for s in (4805, 4806):
        z = np.load(OUT / "corpus_0deg" / ("seed_%d" % s) / "long_steps.npz")
        post = z["post"].astype(np.float64)
        fact = z["factual"].astype(np.float64)
        meta = z["metadata"]
        sel = np.isin(meta[:, 0], list(range(40)))
        W, r2 = ols_jac((post - fact)[sel])
        rows.append((s, W, r2))
    Wc_ols = np.mean([r[1] for r in rows], 0)
    np.savez(OUT / "ols0.npz", W0_ols=Wc_ols)
    json.dump(dict(ols_r2_per_seed=[r[2] for r in rows]),
              open(OUT / "ols0.json", "w", encoding="utf-8"), indent=2)
    print("### ident0 W0_com:\n", np.round(Wc, 6))
    print("### ident0 W0_tau:\n", np.round(Wt, 6))
    print("### ols0  W0_ols:\n", np.round(Wc_ols, 6))


def step_compare():
    rep = np.load(OUT / "rep90.npz")
    rot = json.load(open(OUT / "rotate_pred.json", encoding="utf-8"))
    ident = np.load(OUT / "ident0.npz")
    W90c, W90t = rep["W90_com"], rep["W90_tau"]
    W0c, W0t = ident["W0_com"], ident["W0_tau"]

    def e_f(W0, pred):
        p = np.array(pred)
        denom = np.linalg.norm(W0)
        return float(np.linalg.norm(W0 - p) / max(denom, 1e-12))

    res = dict()
    for name, pr in rot["pred"].items():
        res[name] = dict(e_F_com=e_f(W0c, pr["W0_pred_com"]),
                         e_F_tau=e_f(W0t, pr["W0_pred_tau"]))
    # 逐边（90° 非零边映射到 0° 实测块）
    edge_rows = []
    labels = [("joint_lift", "com"), ("joint_pan", "tau"), ("joint_lift", "tau")]
    for name, pr in rot["pred"].items():
        for (jname, block), j, b in zip(labels, (1, 0, 1), ("com", "tau", "tau")):
            W0 = W0c if b == "com" else W0t
            p = np.array(pr["W0_pred_" + b])
            pred_col = np.argmax(np.abs(p[j]))
            edge_rows.append(dict(R=name, edge_90="%s->%s" % (jname, ("com_x/y/z" if b == "com" else "tx/y/z")),
                                  pred_0_col=int(pred_col), pred_val=float(p[j, pred_col]),
                                  meas_val=float(W0[j, pred_col])))
    # 符号翻转：主边（|W0|>0.1max）异号
    def sign_flips(W0, pred):
        p = np.array(pred)
        thr = 0.1 * np.abs(W0).max()
        m = (np.abs(W0) > thr)
        return int(np.sum(np.sign(W0[m]) * np.sign(p[m]) < 0))
    for name, pr in rot["pred"].items():
        res[name]["sign_flips_com"] = sign_flips(W0c, pr["W0_pred_com"])
        res[name]["sign_flips_tau"] = sign_flips(W0t, pr["W0_pred_tau"])
    eF = max(res["quat"]["e_F_com"], res["quat"]["e_F_tau"])
    sf = res["quat"]["sign_flips_com"] + res["quat"]["sign_flips_tau"]
    verdict = ("rotate_reuse_ok" if (eF <= 0.25 and sf == 0)
               else "reidentify_recommended" if (eF <= 0.50 and sf == 0)
               else "reidentify_required")
    res["verdict"] = dict(e_F=eF, sign_flips=sf, verdict=verdict)
    res["edge_rows"] = edge_rows
    res["sd_compare"] = dict(
        sd_joint_ratio=(ident["sd_joint"] / rep["sd_joint"]).tolist(),
        sd_com_ratio=(ident["sd_com"] / rep["sd_com"]).tolist(),
        sd_tau_ratio=(ident["sd_tau"] / rep["sd_tau"]).tolist())
    json.dump(res, open(OUT / "result.json", "w", encoding="utf-8"),
              indent=2, ensure_ascii=False)
    print(json.dumps(res, ensure_ascii=False, indent=2)[:3000])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", required=True,
                    choices=["rep90", "rotate", "ols90", "collect", "ident0", "compare", "all_offline"])
    ap.add_argument("--seeds", nargs="+", type=int, default=[4805, 4806])
    ap.add_argument("--configs", type=int, default=50)
    ap.add_argument("--smoke", action="store_true")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if a.step == "rep90":
        step_rep90()
    elif a.step == "rotate":
        w, full = load_e2()
        _, G1 = fit_g1(w)
        sd = full.std(0).clip(1e-9)
        Wc, Wt, _ = phys_blocks(G1, sd)
        step_rotate(Wc, Wt)
    elif a.step == "ols90":
        step_ols90()
    elif a.step == "collect":
        step_collect(a.seeds, 2 if a.smoke else a.configs, a.smoke)
    elif a.step == "ident0":
        step_ident0()
    elif a.step == "compare":
        step_compare()
    elif a.step == "all_offline":
        w, full = load_e2()
        G0, G1 = fit_g1(w)
        sd = full.std(0).clip(1e-9)
        Wc, Wt, _ = phys_blocks(G1, sd)
        Wc0, Wt0, _ = phys_blocks(G0, sd)
        np.savez(OUT / "rep90.npz", G0=G0, G1=G1, W90_com=Wc, W90_tau=Wt,
                 W90_com_g0=Wc0, W90_tau_g0=Wt0,
                 sd_joint=sd[JOINTS], sd_com=sd[COM], sd_tau=sd[TAU])
        step_rotate(Wc, Wt)
        step_ols90()


if __name__ == "__main__":
    main()
