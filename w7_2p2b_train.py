# -*- coding: utf-8 -*-
"""w7_2p2b_train.py -- 2.2b 共享修正器闭环重训（2.2b 实测语料，先验冻结）

协议：results/w7_threeway_2p2b/protocol.md（预注册冻结）。
- 语料：results/w7_2p2b_corpus/seed_5201..5212/windows.npz
  （X0[W,28] float64、Tgt[W,8,6]、Ud[W,8,6]、meta[W,2]）。
- 划分（冻结）：train 5201–5208（2880 窗）、val 5209–5210（720）、
  held 5211–5212（720）——val/held 只报数不选型。
- 只重训修正器：PriorNet(76+48->16->48) 噪声先验一步流匹配（σ_r=0.5，
  2.1/2.2 同款代数：z=σ_r·ε、v=(z−Y)/σ_r、推理 â=z−σ_r·v）。
- 学习先验权重从 results/w7_threeway_2p2/models.npz 原样复制（冻结，用户授权）。
- 归一化：2.2b train 划分上新算（状态 xsd 下限 1e-2、tgt/du 下限 1e-6）；
  2.2 旧统计另存 pxmu/pxsd/ptmu/ptsd/pdmu/pdsd 供推理端把冻结先验精确
  重表达进新标准化空间（物理空间预测逐位不变）。cond 训练与推理同裁剪 ±5。
- 输出：results/w7_threeway_2p2b/models.npz + models.meta.json（拒绝覆盖）。
"""
import hashlib
import json
import os
import sys

import numpy as np
import torch
import torch.nn as nn

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
CORPUS = os.path.join(BASE, "results", "w7_2p2b_corpus")
PRIOR_NPZ = os.path.join(BASE, "results", "w7_threeway_2p2", "models.npz")
OUT = os.path.join(BASE, "results", "w7_threeway_2p2b")
N = 8
SIG = 0.5
EPOCHS = 400
LR = 1e-3
BATCH = 256
TRAIN_SEEDS = [5201, 5202, 5203, 5204, 5205, 5206, 5207, 5208]
VAL_SEEDS = [5209, 5210]
HELD_SEEDS = [5211, 5212]
# 48 维 du 展平中 gripper（第 6 关节，不受控）行：帧 k 的行号 = k*6+5。
# 新统计下这些行 dsd=1e-6 下限、dmu≈0，冻结先验在该行的物理预测经重表达会放大
# ~2e4（protocol §7 修订 1）；报数时单列 joints-40（受控行）口径。
GRIP_ROWS = [5, 11, 17, 23, 29, 35, 41, 47]
JOINTS40 = [i for i in range(48) if i not in GRIP_ROWS]


class PriorNet(nn.Module):
    """2.2 同款：cond 76 + a 48 -> 16 -> 48。"""
    def __init__(self, h=16):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(76 + 48, h), nn.ReLU(), nn.Linear(h, 48))

    def forward(self, cond, a):
        return self.net(torch.cat([cond, a], dim=-1))


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_seeds(seeds):
    X0s, Tgts, Uds = [], [], []
    for s in seeds:
        z = np.load(os.path.join(CORPUS, "seed_%d" % s, "windows.npz"))
        X0, Tgt, Ud = z["X0"].astype(np.float64), z["Tgt"].astype(np.float64), \
            z["Ud"].astype(np.float64)
        assert X0.shape == (360, 28) and Tgt.shape == (360, 8, 6) \
            and Ud.shape == (360, 8, 6), "corpus shape mismatch seed_%d" % s
        X0s.append(X0)
        Tgts.append(Tgt)
        Uds.append(Ud)
    return np.concatenate(X0s), np.concatenate(Tgts), np.concatenate(Uds)


def relu(x):
    return np.maximum(x, 0.0)


def mlp(W1, b1, W2, b2, x):
    """批感知 MLP：x [d, n] -> [out, n]（与 runner 的列向量口径一致）。"""
    x = np.atleast_2d(x)
    return (W2 @ relu(W1 @ x + b1[:, None]) + b2[:, None]).squeeze()


def main():
    torch.manual_seed(0)
    np.random.seed(0)
    print("### 2.2b retrain: load corpus + frozen prior", flush=True)

    X0tr, Tgttr, Udtr = load_seeds(TRAIN_SEEDS)
    X0v, Tgtv, Udv = load_seeds(VAL_SEEDS)
    X0h, Tgth, Udh = load_seeds(HELD_SEEDS)

    # ---- 新统计（train 划分；语料建议 xsd 下限 1e-2，tgt/du 下限 1e-6）----
    xmu, xsd = X0tr.mean(0), X0tr.std(0).clip(1e-2)
    tmu, tsd = Tgttr.reshape(-1, 48).mean(0), Tgttr.reshape(-1, 48).std(0).clip(1e-6)
    dmu, dsd = Udtr.reshape(-1, 48).mean(0), Udtr.reshape(-1, 48).std(0).clip(1e-6)
    print("### new stats: xsd range %.3g..%.3g, tsd %.3g..%.3g, dsd %.3g..%.3g"
          % (xsd.min(), xsd.max(), tsd.min(), tsd.max(), dsd.min(), dsd.max()),
          flush=True)

    def make_cond(X0, Tgt):
        c = np.concatenate([(X0 - xmu) / xsd,
                            (Tgt.reshape(len(Tgt), -1) - tmu) / tsd], axis=1)
        return np.clip(c, -5.0, 5.0).astype(np.float32)   # 训练/推理同口径 ±5

    def make_du(Ud):
        return ((Ud.reshape(len(Ud), -1) - dmu) / dsd).astype(np.float32)

    cond_tr, du_tr = make_cond(X0tr, Tgttr), make_du(Udtr)
    cond_va, du_va = make_cond(X0v, Tgtv), make_du(Udv)
    cond_he, du_he = make_cond(X0h, Tgth), make_du(Udh)

    # ---- 冻结学习先验（逐字节复制）+ 旧统计（供推理端重表达）----
    prior = np.load(PRIOR_NPZ)
    lw = [prior["lW1"], prior["lb1"], prior["lW2"], prior["lb2"]]
    pxmu, pxsd = prior["xmu"], prior["xsd"]
    ptmu, ptsd = prior["tmu"], prior["tsd"]
    pdmu, pdsd = prior["dmu"], prior["dsd"]

    # ---- 重训修正器（噪声先验一步流匹配，2.1/2.2 同款代数）----
    cnet = PriorNet(h=16)
    optc = torch.optim.Adam(cnet.parameters(), lr=LR)
    T = torch.from_numpy(cond_tr)
    Yt = torch.from_numpy(du_tr)
    for ep in range(EPOCHS):
        cnet.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), BATCH):
            b = perm[i:i + BATCH]
            eps = torch.randn(len(b), 48)
            z = SIG * eps
            v_tgt = (z - Yt[b]) / SIG          # 2.1 同款：v=(z−Y)/σ，推理 â=z−σ·v
            loss = ((cnet(T[b], z) - v_tgt) ** 2).mean()
            optc.zero_grad()
            loss.backward()
            optc.step()
    cnet.eval()

    # ---- 报数（只报不选型）：修正器 + 冻结先验（重表达后）----
    def report(name, cond, du, raw):
        with torch.no_grad():
            Tc = torch.from_numpy(cond)
            Yc = torch.from_numpy(du)
            torch.manual_seed(1234)            # 固定 ε 序列，可复现
            eps = torch.randn(len(Tc), 48)
            z = SIG * eps
            v_hat = cnet(Tc, z)
            du_hat_norm = z - SIG * v_hat
            mse_corr = ((du_hat_norm - Yc) ** 2).mean().item()
            # 物理 RMSE（新统计反标准化后 vs 原始 Ud）
            du_hat_phys = du_hat_norm.numpy() * dsd + dmu
            rmse_corr_rad = float(np.sqrt(np.mean((du_hat_phys - raw.reshape(len(raw), -1)) ** 2)))
        return mse_corr, rmse_corr_rad

    # 冻结先验在新语料上的参考 MSE（旧统计口径输入，与 2.2 推理同裁剪 ±5）
    def prior_ref(X0, Tgt, du, raw):
        cond_old = np.concatenate([(X0 - pxmu) / pxsd,
                                   (Tgt.reshape(len(Tgt), -1) - ptmu) / ptsd],
                                  axis=1).astype(np.float32)
        cond_old_c = np.clip(cond_old, -5.0, 5.0)
        x_in = np.concatenate([cond_old_c, np.zeros((len(cond_old_c), 48),
                                                    dtype=np.float32)],
                              axis=1).T                          # [124, n]
        prior_old = mlp(lw[0], lw[1], lw[2], lw[3], x_in).T.astype(np.float32)  # [n,48]
        prior_phys = prior_old * pdsd + pdmu          # 物理空间（旧统计反标准化）
        prior_new = (prior_phys - dmu) / dsd          # 精确重表达进新空间
        raw2 = raw.reshape(len(raw), -1)
        mse_prior = float(np.mean((prior_new - du) ** 2))
        mse_prior_j40 = float(np.mean((prior_new[:, JOINTS40] - du[:, JOINTS40]) ** 2))
        rmse_prior_rad = float(np.sqrt(np.mean((prior_phys - raw2) ** 2)))
        rmse_prior_rad_j40 = float(np.sqrt(np.mean(
            (prior_phys[:, JOINTS40] - raw2[:, JOINTS40]) ** 2)))
        return dict(all48=dict(mse_std=mse_prior, rmse_rad=rmse_prior_rad),
                    joints40=dict(mse_std=mse_prior_j40, rmse_rad=rmse_prior_rad_j40))

    r = {}
    for name, (cond, du, raw, X0, Tgt) in {
        "val": (cond_va, du_va, Udv, X0v, Tgtv),
        "held": (cond_he, du_he, Udh, X0h, Tgth),
    }.items():
        mse_corr, rmse_corr = report(name, cond, du, raw)
        pr = prior_ref(X0, Tgt, du, raw)
        r[name] = dict(corrector_mse_std=mse_corr, corrector_rmse_rad=rmse_corr,
                       frozen_prior=pr,
                       note="frozen_prior all48 被 gripper 行放大（dsd 下限 1e-6 × "
                            "先验物理预测 ±0.02 → ~2e4）；受控 5 关节看 joints40；"
                            "推理端先验 gripper 行清零（protocol §7 修订 1）")
        print("### %s: corrector MSE_std=%.6f RMSE_rad=%.6f | frozen prior "
              "all48 MSE_std=%.3f RMSE_rad=%.6f | joints40 MSE_std=%.3f RMSE_rad=%.6f"
              % (name, mse_corr, rmse_corr, pr["all48"]["mse_std"],
                 pr["all48"]["rmse_rad"], pr["joints40"]["mse_std"],
                 pr["joints40"]["rmse_rad"]), flush=True)

    # ---- 导出（拒绝覆盖）----
    os.makedirs(OUT, exist_ok=True)
    out_npz = os.path.join(OUT, "models.npz")
    out_meta = os.path.join(OUT, "models.meta.json")
    if os.path.exists(out_npz):
        raise RuntimeError("Refusing overwrite: " + out_npz)
    cw = [p.detach().numpy() for p in cnet.parameters()]
    np.savez(out_npz,
             lW1=lw[0], lb1=lw[1], lW2=lw[2], lb2=lw[3],      # 冻结先验（逐字节复制）
             cW1=cw[0], cb1=cw[1], cW2=cw[2], cb2=cw[3],      # 重训修正器
             xmu=xmu, xsd=xsd, tmu=tmu, tsd=tsd, dmu=dmu, dsd=dsd,   # 新统计
             pxmu=pxmu, pxsd=pxsd, ptmu=ptmu, ptsd=ptsd,             # 2.2 旧统计
             pdmu=pdmu, pdsd=pdsd)
    meta = dict(
        task="2.2b shared corrector retrain on closed-loop measured corpus (prior frozen)",
        sigma=SIG, h=16, epochs=EPOCHS, lr=LR, batch=BATCH,
        train="2.2b corpus seed_5201-5208 (2880 windows)", val="seed_5209-5210",
        held="seed_5211-5212", report=r,
        cond="state28 + joint_target_progress48 (new stats, clip +/-5)",
        target="du_expert48 open-loop window (new stats)",
        input_norm="(x0-xmu)/xsd, (tgt-tmu)/tsd; xsd floor 1e-2",
        output_norm="du=(raw-dmu)/dsd; floors 1e-6",
        frozen_prior=dict(source=PRIOR_NPZ, sha256=sha256_file(PRIOR_NPZ),
                          note="weights copied verbatim; re-expressed into new du "
                               "space at inference via exact affine "
                               "(prior_old*pdsd+pdmu-dmu)/dsd"),
        corpus_train_sha256={str(s): sha256_file(
            os.path.join(CORPUS, "seed_%d" % s, "windows.npz")) for s in TRAIN_SEEDS},
        train_script_sha256=sha256_file(__file__),
        honesty="only corrector retrained (user authorization 2026-11-07); prior / "
                "E2 operator / upstream core frozen; thresholds unchanged")
    with open(out_meta, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print("### models saved: %s" % out_npz, flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
