# -*- coding: utf-8 -*-
"""oswam_round1_train.py -- 阶段 B：一步 vs K 步生成（不训大模型，CPU）

依据：results/oswam_round1/PREREG.md v4.1（12,315 B / 1107BA1A…）
      + Judger 2026-11-09「开」的 8 条 + 符号口径裁定（按 PREREG 正号）。

**符号约定（PREREG §1 正号，Judger 定死；不用 2.1 代码的减号）**：
      v_θ 训练目标  v = (a_expert − z)/σ_r
      一步推理      â = z + σ_r·v_θ(z, cond, t=σ_r)
      K 步推理      x_{0}=σ_r·ε, σ_k=σ_r(1−k/K), x_{k+1}=x_k+(σ_r/K)·v_θ(x_k,cond,σ_k)
  跑前有 sign_selftest() 两条硬闸：正号必须逐位还原，取反必须明显偏离。

架构：T-CondPriorNet = Linear(76+96+1, h=16) + ReLU + Linear(h, 96)
      （与 w7_actiongen.PriorNet 同族，仅多一个 t=σ_r 标量输入；输入顺序 concat(cond, z, t)）
A1/A2/A3 共用**同一权重**（一次训练）；A4 只列不判。

算力：≤2 次训练 × ≤2 h，本脚本 1 次训练；总墙钟打印，超 6 h 由 Monitor 报停。
用法：python -X utf8 oswam_round1_train.py
"""
from __future__ import annotations

import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
OUT = BASE / "results" / "oswam_round1"
E2 = BASE / "results" / "causal_yaw90_e2"
HO = BASE / "results" / "w7_heldout"
sys.path.insert(0, str(BASE))
sys.path.insert(0, CORE)

from w7_actiongen import PriorNet, N, SIG, BODY  # noqa: E402  只读资产（结构参照）

TRAIN_SEEDS = (1106, 1107)
TRAIN_CONFIGS = list(range(40))
HELDOUT_SEEDS = (3906, 3907, 3908, 3909, 3910, 3911)

EPOCHS = 400
LR = 1e-3
BATCH = 256
H = 16
SIGMA_LO, SIGMA_HI = 0.05, 1.0      # σ_r ~ U(0.05, 1.0]（逐样本，seed=0）
SIG_R = SIG                          # 推理固定的 σ_r = 0.5
KS = (5, 10)
EPS_SEEDS = (0, 1, 2, 3, 4)          # ε 主口径 seed=0 + 稳健行 1..4（共 5 次）
TOL_MAIN = 0.02
TOL_SECONDARY = 0.01

N_OBS, N_CMD, N_OUT = 28, N * 6, N * 12


# ---------------------------------------------------------------- 网络
class TCondPriorNet(nn.Module):
    """t/σ 条件化的 PriorNet 同族网络：concat(cond, z, t) -> v。"""

    def __init__(self, h=H):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(N_OBS + N_CMD + N_OUT + 1, h), nn.ReLU(),
                                 nn.Linear(h, N_OUT))

    def forward(self, cond, z, t):
        if t.dim() == 0:
            t = t.expand(z.shape[0])[:, None]
        elif t.dim() == 1:
            t = t[:, None]
        return self.net(torch.cat([cond, z, t], dim=1))


# ---------------------------------------------------------------- 工具
def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_npz(p: Path) -> dict:
    z = np.load(p)
    return {k: z[k] for k in z.keys()}


def slices(z: dict):
    """PREREG §2 三式。"""
    obs = z["factual"][:, 0]                                     # (W,28)
    cmd = z["applied_target"][:, 0:N] - z["factual_applied_target"][:, 0:N]   # (W,8,6)
    a = (z["post"] - z["factual"])[:, 0:N][:, :, BODY]           # (W,8,12)
    return obs, cmd, a


def delta_r2(pred: np.ndarray, true: np.ndarray) -> float:
    """2.1 同式：1 − Σ(pred−true)²/Σ(true−mean)²。"""
    res = pred - true
    den = np.sum((true - true.mean()) ** 2)
    return float(1 - np.sum(res ** 2) / max(den, 1e-12))


def sign_selftest() -> dict:
    """Judger 要求的两条硬闸：正号还原、取反偏离。"""
    rng = np.random.RandomState(12345)
    a = rng.randn(6, N_OUT).astype(np.float32)
    z = (0.5 * rng.randn(6, N_OUT)).astype(np.float32)
    s = 0.5
    v = (a - z) / s
    a_pos = z + s * v
    a_neg = z + s * (-v)
    err_pos = float(np.max(np.abs(a_pos - a)))
    err_neg = float(np.max(np.abs(a_neg - a)))
    ok_pos = err_pos < 1e-6
    ok_neg = err_neg > 1e-3
    print("[SIGN SELFTEST] positive-convention reconstruct max|a_hat-a| = %.3e  -> %s"
          % (err_pos, "PASS" if ok_pos else "FAIL"))
    print("[SIGN SELFTEST] negated-v deviates       max|a_hat-a| = %.3e  -> %s"
          % (err_neg, "PASS" if ok_neg else "FAIL"))
    return {"err_positive": err_pos, "err_negated": err_neg,
            "pass_positive": bool(ok_pos), "pass_negated": bool(ok_neg),
            "convention": "PREREG 正号：v=(a-z)/sigma, ahat=z+sigma*v"}


def check_gate_files() -> dict:
    """训练前核对 data_sha / slice_check 与盘上一致（Judger 条件 4）。"""
    p_sha = OUT / "data_sha.json"
    p_sc = OUT / "slice_check.json"
    d = json.loads(p_sha.read_text(encoding="utf-8"))
    s = json.loads(p_sc.read_text(encoding="utf-8"))
    cur_sha = sha256(p_sha)
    cur_sc = sha256(p_sc)
    pin = s.get("data_sha_json", {})
    mism = []
    for rel, ent in d.get("files", {}).items():
        p = BASE / rel
        if not p.exists():
            mism.append((rel, "missing"))
        elif sha256(p) != ent.get("sha256"):
            mism.append((rel, "sha-mismatch"))
    ok = (pin.get("sha256") == cur_sha) and (cur_sc == sha256(p_sc)) and not mism
    rec = {"data_sha": cur_sha, "slice_check": cur_sc,
           "slice_check_pins_data_sha": pin.get("sha256") == cur_sha,
           "corpus_rehash_ok": not mism, "mismatches": mism,
           "gate_ok": bool(ok)}
    print("[GATE] data_sha=%s slice_check=%s pin_ok=%s corpus_rehash_ok=%s -> %s"
          % (cur_sha[:16], cur_sc[:16], rec["slice_check_pins_data_sha"],
             rec["corpus_rehash_ok"], "PASS" if ok else "FAIL"))
    return rec


def main() -> int:
    t_start = time.perf_counter()
    torch.manual_seed(0)
    np.random.seed(0)

    gate = check_gate_files()
    if not gate["gate_ok"]:
        print("ABORT: 闸门文件与盘上不一致，拒绝训练", gate["mismatches"])
        return 1
    st = sign_selftest()
    if not (st["pass_positive"] and st["pass_negated"]):
        print("ABORT: 符号自检未通过")
        return 1

    # ---------------- 训练数据（1106+1107 configs 0-39）----------------
    tr_obs, tr_cmd, tr_a = [], [], []
    for s in TRAIN_SEEDS:
        z = load_npz(E2 / ("seed_%d" % s) / "long_steps.npz")
        sel = np.isin(z["metadata"][:, 0], TRAIN_CONFIGS)
        o, c, a = slices(z)
        tr_obs.append(o[sel]); tr_cmd.append(c[sel]); tr_a.append(a[sel])
    X = np.concatenate(tr_obs)
    Cmd = np.concatenate(tr_cmd)
    A = np.concatenate(tr_a)
    W = len(X)
    print("[DATA] train windows = %d (configs 0-%d, seeds %s)" % (W, TRAIN_CONFIGS[-1], TRAIN_SEEDS))

    # 标准化：训练集逐通道，xsd≥1e-2、tgt/du≥1e-6（PREREG §2）
    xmu, xsd = X.mean(0), X.std(0).clip(1e-2)
    cmu, csd = Cmd.reshape(-1, 6).mean(0), Cmd.reshape(-1, 6).std(0).clip(1e-6)
    # 目标标准化按 12 个机体通道逐维统计（再广播到 8 帧），不是按 96 维扁平统计
    ymu, ysd = A.reshape(-1, 12).mean(0), A.reshape(-1, 12).std(0).clip(1e-6)
    cond_tr = np.concatenate([(X - xmu) / xsd,
                              ((Cmd - cmu) / csd).reshape(W, -1)], axis=1).astype(np.float32)
    a_tr = ((A - ymu) / ysd).reshape(W, N_OUT).astype(np.float32)
    print("[NORM] cond dim = %d (=obs %d + cmd %d) ; a dim = %d"
          % (cond_tr.shape[1], N_OBS, N_CMD, a_tr.shape[1]))

    # ---------------- 训练（一次，A1/A2/A3 共用）----------------
    net = TCondPriorNet(H)
    n_params = int(sum(p.numel() for p in net.parameters()))
    print("[MODEL] params = %d (<=1e4: %s)" % (n_params, n_params <= 10000))
    opt = torch.optim.Adam(net.parameters(), lr=LR)
    Tcond = torch.from_numpy(cond_tr)
    Atgt = torch.from_numpy(a_tr)
    rng = np.random.RandomState(0)          # σ 与 ε 的采样器（seed=0，写死）

    t_train0 = time.perf_counter()
    for ep in range(EPOCHS):
        net.train()
        sig = rng.uniform(SIGMA_LO, SIGMA_HI, size=W).astype(np.float32)   # 逐样本 σ_r
        eps = rng.randn(W, N_OUT).astype(np.float32)
        z0 = torch.from_numpy(sig[:, None] * eps)
        vt = torch.from_numpy((a_tr - sig[:, None] * eps) / sig[:, None])  # (a-z)/σ
        tvec = torch.from_numpy(sig)
        perm = torch.randperm(W)
        for i in range(0, W, BATCH):
            b = perm[i:i + BATCH]
            loss = ((net(Tcond[b], z0[b], tvec[b]) - vt[b]) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
        if ep % 100 == 0 or ep == EPOCHS - 1:
            print("  epoch %3d  loss=%.6e" % (ep, float(loss)), flush=True)
    train_wall = time.perf_counter() - t_train0
    net.eval()
    print("[TRAIN] wall = %.2f s" % train_wall)

    # ---------------- A1 先验算子（只读复用 2.1）----------------
    t_e0 = time.perf_counter()
    from w7_oswam_2p1 import fit_corrected_prior, causal_prior_vec  # noqa: E402
    assets = fit_corrected_prior(list(TRAIN_SEEDS), TRAIN_CONFIGS)
    e_fit_wall = time.perf_counter() - t_e0
    print("[E] corrected prior assets fitted in %.2f s" % e_fit_wall)

    # ---------------- 推理函数 ----------------
    def cond_of(obs, cmd):
        return np.concatenate([(obs - xmu) / xsd,
                               ((cmd - cmu) / csd).reshape(len(obs), -1)], axis=1).astype(np.float32)

    def v_theta(cond, z, t):
        with torch.no_grad():
            return net(torch.from_numpy(cond), torch.from_numpy(z),
                       torch.full((len(cond),), float(t), dtype=torch.float32)).numpy()

    def one_step(cond, prior_std, eps):
        z = (0.5 * prior_std + SIG_R * eps).astype(np.float32) if prior_std is not None \
            else (SIG_R * eps).astype(np.float32)
        return (z + SIG_R * v_theta(cond, z, SIG_R)).reshape(-1, N, 12) * ysd + ymu

    def k_step(cond, eps, K):
        x = (SIG_R * eps).astype(np.float32)
        for k in range(K):
            sk = SIG_R * (1.0 - k / K)
            x = x + (SIG_R / K) * v_theta(cond, x, sk)
        return x.reshape(-1, N, 12) * ysd + ymu

    # ---------------- 留出评估 ----------------
    def eval_arms(eps_seed):
        per = {k: [] for k in ["A1", "A2", "A3_K5", "A3_K10"]}
        detail = {k: [] for k in per}
        for sd in HELDOUT_SEEDS:
            z = load_npz(HO / ("seed_%d" % sd) / "long_steps.npz")
            schema = json.loads((HO / ("seed_%d" % sd) / "schema.json").read_text(encoding="utf-8"))
            obs, cmd, a_true = slices(z)
            meta = z["metadata"]
            cond = cond_of(obs, cmd)
            ctx = np.stack([np.array([1.0, *schema["conditions"][int(m)]["target"][:5],
                                      schema["conditions"][int(m)]["height"]]) for m in meta[:, 0]])
            ud = z["applied_target"][:, 0:N] - z["factual_applied_target"][:, 0:N]
            prior = np.stack([causal_prior_vec(assets, ctx[i], ud[i]) for i in range(len(obs))])
            prior_std = ((prior - ymu) / ysd).reshape(len(obs), -1).astype(np.float32)
            erng = np.random.RandomState(eps_seed)
            eps = erng.randn(len(obs), N_OUT).astype(np.float32)
            preds = {
                "A1": one_step(cond, prior_std, eps),
                "A2": one_step(cond, None, eps),
                "A3_K5": k_step(cond, eps, 5),
                "A3_K10": k_step(cond, eps, 10),
            }
            for k, p in preds.items():
                per[k].append(delta_r2(p, a_true))
                res = (p - a_true).reshape(-1)
                detail[k].append({"seed": int(sd), "r2": float(delta_r2(p, a_true)),
                                  "rmse_pooled": float(np.sqrt(np.mean(res ** 2))),
                                  "abs_max": float(np.max(np.abs(res))),
                                  "per_dim_rmse": np.sqrt(np.mean((p - a_true) ** 2, axis=(0, 1))).tolist()})
        return per, detail

    print("[EVAL] main ε seed = 0 ...")
    t_ev0 = time.perf_counter()
    per_main, detail_main = eval_arms(0)
    eval_wall = time.perf_counter() - t_ev0
    mean_r2 = {k: float(np.mean(v)) for k, v in per_main.items()}
    print("[EVAL] " + "  ".join("%s=%.4f" % (k, v) for k, v in mean_r2.items()))

    # 稳健行：ε seed 1..4（与主口径 seed=0 合成 5 次）
    robust = {}
    for k in per_main:
        robust[k] = [mean_r2[k]]
    for es in EPS_SEEDS[1:]:
        per_e, _ = eval_arms(es)
        for k in per_main:
            robust[k].append(float(np.mean(per_e[k])))
    robust_stat = {k: {"values": [float(x) for x in v],
                       "mean5": float(np.mean(v)),
                       "spread_max_min": float(np.max(v) - np.min(v))} for k, v in robust.items()}

    # 延迟（per-window，CPU；seed 3906 的 600 窗）
    z0 = load_npz(HO / "seed_3906" / "long_steps.npz")
    schema0 = json.loads((HO / "seed_3906" / "schema.json").read_text(encoding="utf-8"))
    obs0, cmd0, _ = slices(z0)
    cond0 = cond_of(obs0, cmd0)
    ctx0 = np.stack([np.array([1.0, *schema0["conditions"][int(m)]["target"][:5],
                               schema0["conditions"][int(m)]["height"]]) for m in z0["metadata"][:, 0]])
    ud0 = z0["applied_target"][:, 0:N] - z0["factual_applied_target"][:, 0:N]
    prior0 = np.stack([causal_prior_vec(assets, ctx0[i], ud0[i]) for i in range(len(obs0))])
    prior0_std = ((prior0 - ymu) / ysd).reshape(len(obs0), -1).astype(np.float32)
    eps0 = np.random.RandomState(0).randn(len(obs0), N_OUT).astype(np.float32)
    lat = {}
    for name in ("A1", "A2", "A3_K5", "A3_K10"):
        ts = []
        for i in range(len(obs0)):
            t0 = time.perf_counter()
            c1, e1, p1 = cond0[i:i + 1], eps0[i:i + 1], None
            if name == "A1":
                one_step(c1, prior0_std[i:i + 1], e1)
            elif name == "A2":
                one_step(c1, None, e1)
            elif name == "A3_K5":
                k_step(c1, e1, 5)
            else:
                k_step(c1, e1, 10)
            ts.append((time.perf_counter() - t0) * 1000.0)
        lat[name] = {"p50_ms": float(np.percentile(ts, 50)), "p95_ms": float(np.percentile(ts, 95))}
    print("[LAT] " + "  ".join("%s p95=%.3fms" % (k, v["p95_ms"]) for k, v in lat.items()))

    # ---------------- 门 ----------------
    a2 = mean_r2["A2"]
    gate1 = bool(a2 >= mean_r2["A3_K5"] - TOL_MAIN and a2 >= mean_r2["A3_K10"] - TOL_MAIN)
    gate1_sec = bool(a2 >= mean_r2["A3_K5"] - TOL_SECONDARY and a2 >= mean_r2["A3_K10"] - TOL_SECONDARY)
    g2_diff = float(mean_r2["A1"] - a2)
    g3_ratio_k5 = float(lat["A3_K5"]["p95_ms"] / max(lat["A2"]["p95_ms"], 1e-9))
    total_wall = time.perf_counter() - t_start

    # 冻结对照行（引用，不重跑）
    ref = {}
    p21 = BASE / "results" / "w7_oswam_2p1" / "result.json"
    if p21.exists():
        d21 = json.loads(p21.read_text(encoding="utf-8"))
        ref["w7_oswam_2p1_frozen"] = {
            "note": "2.1 冻结行（引用，不重跑）：同数据、同指标、训练配方不同",
            "agg": d21.get("agg"), "gate1": d21.get("gate1_causal_ge_learned"),
            "gate2": d21.get("gate2_min_ge_noise_plus_0p05")}
    ph = HO / "w7_heldout_result.json"
    if ph.exists():
        dh = json.loads(ph.read_text(encoding="utf-8"))
        ref["old_w7_frozen"] = {"note": "旧 W7 per-prior 行（冻结，不重跑）", "agg": dh.get("agg"),
                                "gate1": dh.get("gate1"), "gate2": dh.get("gate2")}

    report = {
        "task": "OSWAM round1: one-step vs K-step action generation (shared t/sigma-conditioned v_theta)",
        "prereg": {"path": "results/oswam_round1/PREREG.md", "sha256": sha256(OUT / "PREREG.md"),
                   "bytes": (OUT / "PREREG.md").stat().st_size},
        "gates_files": gate,
        "sign_convention": st,
        "model": {"name": "TCondPriorNet", "h": H, "params": n_params,
                  "arch": "Linear(76+96+1,h)+ReLU+Linear(h,96)", "input_order": "concat(cond, z, t)",
                  "t": "scalar sigma_r (float32)", "shared_weights": "A1/A2/A3 共用同一权重（一次训练）"},
        "training": {"epochs": EPOCHS, "lr": LR, "batch": BATCH, "seeds": list(TRAIN_SEEDS),
                     "configs": TRAIN_CONFIGS, "windows": int(W),
                     "sigma_sampler": "U(0.05,1.0] per-sample per-epoch, RandomState(0)",
                     "train_wall_s": float(train_wall), "e_fit_wall_s": float(e_fit_wall),
                     "eval_main_wall_s": float(eval_wall), "total_wall_s": float(total_wall)},
        "data": {"data_sha": gate["data_sha"], "slice_check": gate["slice_check"],
                 "standardization": {"xsd_floor": 1e-2, "cmd_sd_floor": 1e-6, "target_sd_floor": 1e-6,
                                     "xmu": xmu.tolist(), "xsd": xsd.tolist(), "cmu": cmu.tolist(),
                                     "csd": csd.tolist(), "ymu": ymu.tolist(), "ysd": ysd.tolist()}},
        "arms": {
            "A1": {"desc": "causal prior a_bar=E*U_do + one step (sigma_r=0.5)",
                   "r2_mean": mean_r2["A1"], "r2_per_seed": per_main["A1"], "detail": detail_main["A1"]},
            "A2": {"desc": "noise prior a_bar=0 + one step (MAIN arm)",
                   "r2_mean": mean_r2["A2"], "r2_per_seed": per_main["A2"], "detail": detail_main["A2"]},
            "A3_K5": {"desc": "same weights K=5 Euler steps",
                      "r2_mean": mean_r2["A3_K5"], "r2_per_seed": per_main["A3_K5"], "detail": detail_main["A3_K5"]},
            "A3_K10": {"desc": "same weights K=10 Euler steps",
                       "r2_mean": mean_r2["A3_K10"], "r2_per_seed": per_main["A3_K10"], "detail": detail_main["A3_K10"]},
            "A4_reference": {"desc": "R_full 2.4b closed-loop numbers (只列不判，口径不同)",
                             "closed_loop_success": "10/10", "joint_rms_mean": 0.001691,
                             "recovery": "3/3", "p95_ms": 1.14,
                             "source": "results/w7_2p4b_60hz_0deg_retrain/README.md"},
        },
        "metrics_note": "主表 pooled RMSE（8x12 全元素）/ max（8x12）+ 每维 RMSE；"
                        "原名 joint_rms/joint_max，口径未变，改名避免与 M2 命令口径混",
        "gates": {
            "G1_main": {"rule": "ΔR²(A2) >= ΔR²(A3_K5)−0.02 且 >= ΔR²(A3_K10)−0.02",
                        "value": {"A2": a2, "A3_K5": mean_r2["A3_K5"], "A3_K10": mean_r2["A3_K10"]},
                        "pass": gate1},
            "G1_secondary_0p01": {"rule": "同式容差 0.01（次级读数，不设门）", "pass": gate1_sec},
            "G1_sensitivity_max_A1_A2": {
                "rule": "max(A1,A2) vs A3（偏乐观，仅敏感性）",
                "max_A1_A2": max(mean_r2["A1"], a2),
                "pass": bool(max(mean_r2["A1"], a2) >= mean_r2["A3_K5"] - TOL_MAIN
                             and max(mean_r2["A1"], a2) >= mean_r2["A3_K10"] - TOL_MAIN)},
            "G2_prior_gap": {"rule": "ΔR²(A1)−ΔR²(A2) 只报告；>0.05 须独立复制",
                             "value": g2_diff, "needs_replication": bool(g2_diff > 0.05)},
            "G3_latency": {"rule": "p95 一步 vs K 步，只报告；预期≈1/K",
                           "p95_ms": {k: v["p95_ms"] for k, v in lat.items()},
                           "ratio_K5_over_1step": g3_ratio_k5},
        },
        "robustness_eps_5runs": robust_stat,
        "frozen_reference_rows": ref,
        "verdict": {"G1_pass": gate1,
                    "conclusion": ("同一 t/σ 条件化 v_θ 下，一步不劣于同场 K 步（K=5,10）"
                                   if gate1 else "形式命题未成立：一步劣于 K 步超过 0.02（负结果照记，不换口径）")},
        "compute": {"trainings": 1, "params": n_params, "cpu": True,
                    "total_wall_s": float(total_wall),
                    "limits": {"trainings_max": 2, "hours_per_training": 2, "total_hours": 6}},
        "script": {"path": str(Path(__file__).resolve()), "bytes": Path(__file__).stat().st_size,
                   "sha256": sha256(Path(__file__).resolve())},
    }
    p_out = OUT / "result.json"
    p_out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("[OUT] result.json %d B sha256=%s" % (p_out.stat().st_size, sha256(p_out)))
    print("[G1] pass=%s  A2=%.4f  A3_K5=%.4f  A3_K10=%.4f" %
          (gate1, a2, mean_r2["A3_K5"], mean_r2["A3_K10"]))
    print("[G2] A1−A2=%.4f (needs_replication=%s)" % (g2_diff, g2_diff > 0.05))
    print("[DONE] total wall = %.1f s" % total_wall)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
