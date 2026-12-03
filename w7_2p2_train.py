# -*- coding: utf-8 -*-
"""w7_2p2_train.py -- 2.2 学习先验 + 共享修正器训练（E2 语料，噪声先验 σ_r=0.5）

协议：results/w7_threeway_2p2/protocol.md（预注册冻结）。
- 划分：1106/1107 cfg 0-39 训练、1108 验证（超参全冻结，验证只报数不选型）。
- 任务映射：(步前状态 28ch, 8 帧关节响应增量 48) -> du 8 帧 do-剂量增量 (48)。
- 学习先验：PriorNet(124->16->48)，监督 du_expert；
- 修正器：同结构，噪声先验 z=σ_r·ε，v=(du−z)/σ_r，σ_r=0.5（2.1 同款代数）；
- 输出：results/w7_threeway_2p2/models.npz + models.meta.json（拒绝覆盖）。
"""
import json
import os
import sys

import numpy as np
import torch
import torch.nn as nn

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
OUT = os.path.join(BASE, "results", "w7_threeway_2p2")
N = 8
SIG = 0.5
EPOCHS = 400
LR = 1e-3
BATCH = 256


class PriorNet(nn.Module):
    """2.2 版：cond 76 + a 48 -> 16 -> 48。"""
    def __init__(self, h=16):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(76 + 48, h), nn.ReLU(), nn.Linear(h, 48))

    def forward(self, cond, a):
        return self.net(torch.cat([cond, a], dim=-1))


def load_windows(seed):
    z = np.load(os.path.join(E2, "seed_%d" % seed, "long_steps.npz"))
    post, fact = z["post"], z["factual"]
    applied, fapp = z["applied_target"], z["factual_applied_target"]
    meta = z["metadata"]
    X0, Ud, Tgt = [], [], []
    for i in range(len(post)):
        X0.append(fact[i, 0])                          # [28] 步前状态
        Ud.append((applied - fapp)[i, :N])             # [8,6] do-剂量（专家动作）
        Tgt.append((post - fact)[i, :N, :6])           # [8,6] 关节响应增量（目标进度）
    return np.stack(X0), np.stack(Ud), np.stack(Tgt), meta


def main():
    torch.manual_seed(0)
    np.random.seed(0)
    X0tr, Udtr, Tgttr = [], [], []
    for s in (1106, 1107):
        X0, Ud, Tgt, meta = load_windows(s)
        sel = np.isin(meta[:, 0], list(range(40)))
        X0tr.append(X0[sel])
        Udtr.append(Ud[sel])
        Tgttr.append(Tgt[sel])
    X0tr = np.concatenate(X0tr)
    Udtr = np.concatenate(Udtr)
    Tgttr = np.concatenate(Tgttr)
    X0v, Udv, Tgtv, metav = load_windows(1108)

    xmu, xsd = X0tr.mean(0), X0tr.std(0).clip(1e-1)     # 下限 1e-1：近零方差通道
    tmu, tsd = Tgttr.reshape(-1, 48).mean(0), Tgttr.reshape(-1, 48).std(0).clip(1e-9)
    dmu, dsd = Udtr.reshape(-1, 48).mean(0), Udtr.reshape(-1, 48).std(0).clip(1e-9)
    # （闭环实测态下 yaw/rate/torque_z 等通道 xsd~1e-6..1e-8，语料内无信息且标准化
    #   发散 1e5+；torque_z 实测 ~0.7 N·m，下限 1e-1 使归一化 ≤~7，与训练分布一致
    #   ——protocol §8 已记）

    cond_tr = np.concatenate([(X0tr - xmu) / xsd,
                              (Tgttr.reshape(len(Tgttr), -1) - tmu) / tsd],
                             axis=1).astype(np.float32)          # [n,76]
    du_tr = ((Udtr.reshape(len(Udtr), -1) - dmu) / dsd).astype(np.float32)
    cond_va = np.concatenate([(X0v - xmu) / xsd,
                              (Tgtv.reshape(len(Tgtv), -1) - tmu) / tsd],
                             axis=1).astype(np.float32)
    du_va = ((Udv.reshape(len(Udv), -1) - dmu) / dsd).astype(np.float32)

    T = torch.from_numpy(cond_tr)
    Yt = torch.from_numpy(du_tr)

    # ---- 学习先验（AIT 式）----
    pnet = PriorNet(h=16)
    opt = torch.optim.Adam(pnet.parameters(), lr=LR)
    for ep in range(EPOCHS):
        pnet.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), BATCH):
            b = perm[i:i + BATCH]
            a = pnet(T[b], torch.zeros(len(b), 48))
            loss = ((a - Yt[b]) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    pnet.eval()

    # ---- 修正器（噪声先验一步流匹配，σ_r=0.5，2.1 同款代数）----
    cnet = PriorNet(h=16)
    optc = torch.optim.Adam(cnet.parameters(), lr=LR)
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

    # ---- 验证损失（只报数）----
    Tv = torch.from_numpy(cond_va)
    Yv = torch.from_numpy(du_va)
    with torch.no_grad():
        va_prior = ((pnet(Tv, torch.zeros(len(Tv), 48)) - Yv) ** 2).mean().item()
        eps = torch.randn(len(Tv), 48)
        z = SIG * eps
        v_hat = cnet(Tv, z)
        va_corr = (((z - SIG * v_hat) - Yv) ** 2).mean().item()

    # ---- 导出（拒绝覆盖）----
    os.makedirs(OUT, exist_ok=True)
    out_npz = os.path.join(OUT, "models.npz")
    out_meta = os.path.join(OUT, "models.meta.json")
    if os.path.exists(out_npz):
        raise RuntimeError("Refusing overwrite: " + out_npz)
    lw = [p.detach().numpy() for p in pnet.parameters()]
    cw = [p.detach().numpy() for p in cnet.parameters()]
    np.savez(out_npz, lW1=lw[0], lb1=lw[1], lW2=lw[2], lb2=lw[3],
             cW1=cw[0], cb1=cw[1], cW2=cw[2], cb2=cw[3],
             xmu=xmu, xsd=xsd, tmu=tmu, tsd=tsd, dmu=dmu, dsd=dsd)
    meta = dict(task="2.2 learned prior + shared corrector", sigma=SIG, h=16,
                epochs=EPOCHS, lr=LR, batch=BATCH,
                train="seed_1106/1107 cfg0-39", val="seed_1108",
                cond="state28 + joint_response48", target="du_expert48 (applied-factual)",
                val_loss=dict(prior_mse=va_prior, corrector_mse=va_corr),
                input_norm="(x0-xmu)/xsd, (tgt-tmu)/tsd", output_norm="du=(raw-dmu)/dsd")
    with open(out_meta, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print("### val prior MSE=%.6f corrector MSE=%.6f" % (va_prior, va_corr))
    print("### models saved")
    print("### DONE")


if __name__ == "__main__":
    main()
