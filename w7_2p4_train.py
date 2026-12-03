# -*- coding: utf-8 -*-
"""w7_2p4_train.py -- 2.4 DAgger 聚合训练器（第 k 轮：健康语料 ∪ rollout 1..k）

协议：results/w7_2p4_corr/protocol.md（预注册冻结）。
- 用法：python w7_2p4_train.py --round k（k=1..3）。
- 训练集 = 2.2b 健康语料 train（5201–5208）∪ 本轮及以前全部 rollout 窗；
  统计在当轮聚合训练集上新算（xsd 下限 1e-2、tgt/du 下限 1e-6），cond ±5 裁剪。
- 修正器：PriorNet(76+48->16->48) 噪声先验一步流匹配（σ_r=0.5、400 ep、Adam
  1e-3、batch 256、seed 0——2.2b 同款）。
- 报数（只报不选型）：2.2b 语料 val 5209–5210 / held 5211–5212，用当轮统计。
- 输出（拒绝覆盖）：results/w7_2p4_corr/models_r{k}.npz + models_r{k}.meta.json。
"""
import argparse
import hashlib
import json
import os
import sys

import numpy as np
import torch
import torch.nn as nn

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
CORPUS = os.path.join(BASE, "results", "w7_2p2b_corpus")
ROLLOUT = os.path.join(BASE, "results", "w7_2p4_corr", "rollout")
PRIOR_NPZ = os.path.join(BASE, "results", "w7_threeway_2p2b", "models.npz")
OUT = os.path.join(BASE, "results", "w7_2p4_corr")
HEALTHY_TRAIN = [5201, 5202, 5203, 5204, 5205, 5206, 5207, 5208]
VAL_SEEDS = [5209, 5210]
HELD_SEEDS = [5211, 5212]
N = 8
SIG = 0.5
EPOCHS = 400
LR = 1e-3
BATCH = 256


class PriorNet(nn.Module):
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


def load_npz(path, min_windows=30):
    z = np.load(path)
    X0 = z["X0"].astype(np.float64)
    Tgt = z["Tgt"].astype(np.float64)
    Ud = z["Ud"].astype(np.float64)
    assert X0.shape[1:] == (28,) and Tgt.shape[1:] == (8, 6) \
        and Ud.shape[1:] == (8, 6), "schema mismatch: " + path
    assert len(X0) >= min_windows, "too few windows (%d): %s" % (len(X0), path)
    return X0, Tgt, Ud, len(X0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--round", type=int, required=True, choices=[1, 2, 3])
    ap.add_argument("--out", default=None, help="输出目录覆写（仅烟测；正式用默认）")
    ap.add_argument("--rollout-root", default=None,
                    help="rollout 根目录覆写（仅烟测；正式用默认）")
    a = ap.parse_args()
    k = a.round
    out_dir = a.out or OUT
    rollout_root = a.rollout_root or ROLLOUT
    torch.manual_seed(0)
    np.random.seed(0)
    print("### 2.4 train round %d: aggregate load" % k, flush=True)

    X0s, Tgts, Uds, srcs = [], [], [], []
    for s in HEALTHY_TRAIN:
        p = os.path.join(CORPUS, "seed_%d" % s, "windows.npz")
        X0, Tgt, Ud, n = load_npz(p)
        X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud)
        srcs.append((p, n))
    for r in range(1, k + 1):
        for s in (5301 + (r - 1) * 8 + i for i in range(8)):
            p = os.path.join(rollout_root, "r%d" % r, "seed_%d" % s, "windows.npz")
            X0, Tgt, Ud, n = load_npz(p)
            X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud)
            srcs.append((p, n))
    X0tr = np.concatenate(X0s)
    Tgttr = np.concatenate(Tgts)
    Udtr = np.concatenate(Uds)
    print("### train windows=%d from %d files" % (len(X0tr), len(srcs)), flush=True)

    # ---- 当轮统计 ----
    xmu, xsd = X0tr.mean(0), X0tr.std(0).clip(1e-2)
    tmu, tsd = Tgttr.reshape(-1, 48).mean(0), Tgttr.reshape(-1, 48).std(0).clip(1e-6)
    dmu, dsd = Udtr.reshape(-1, 48).mean(0), Udtr.reshape(-1, 48).std(0).clip(1e-6)

    def make_cond(X0, Tgt):
        c = np.concatenate([(X0 - xmu) / xsd,
                            (Tgt.reshape(len(Tgt), -1) - tmu) / tsd], axis=1)
        return np.clip(c, -5.0, 5.0).astype(np.float32)

    def make_du(Ud):
        return ((Ud.reshape(len(Ud), -1) - dmu) / dsd).astype(np.float32)

    cond_tr = make_cond(X0tr, Tgttr)
    du_tr = make_du(Udtr)

    # ---- 训练修正器 ----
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
            v_tgt = (z - Yt[b]) / SIG
            loss = ((cnet(T[b], z) - v_tgt) ** 2).mean()
            optc.zero_grad()
            loss.backward()
            optc.step()
    cnet.eval()

    # ---- 报数（2.2b val/held 冻结报数集，用当轮统计）----
    report = {}
    for name, seeds in (("val", VAL_SEEDS), ("held", HELD_SEEDS)):
        X0v, Tgv, Udv, _ = load_npz(os.path.join(CORPUS, "seed_%d" % seeds[0],
                                                 "windows.npz"))
        for s in seeds[1:]:
            x0, tg, ud, _ = load_npz(os.path.join(CORPUS, "seed_%d" % s,
                                                  "windows.npz"))
            X0v = np.concatenate([X0v, x0]); Tgv = np.concatenate([Tgv, tg])
            Udv = np.concatenate([Udv, ud])
        cv, dv = make_cond(X0v, Tgv), make_du(Udv)
        with torch.no_grad():
            Tc = torch.from_numpy(cv)
            Yc = torch.from_numpy(dv)
            torch.manual_seed(1234)
            eps = torch.randn(len(Tc), 48)
            z = SIG * eps
            v_hat = cnet(Tc, z)
            a_hat = z - SIG * v_hat
            mse = ((a_hat - Yc) ** 2).mean().item()
        rmse_rad = float(np.sqrt(np.mean(
            ((a_hat.numpy() * dsd + dmu) - Udv.reshape(len(Udv), -1)) ** 2)))
        report[name] = dict(mse_std=mse, rmse_rad=rmse_rad)
        print("### round %d %s: corrector MSE_std=%.6f RMSE_rad=%.6f"
              % (k, name, mse, rmse_rad), flush=True)

    # ---- 导出（拒绝覆盖）----
    prior = np.load(PRIOR_NPZ)                       # 只借 px* 统计保持 schema 一致
    out_npz = os.path.join(out_dir, "models_r%d.npz" % k)
    out_meta = os.path.join(out_dir, "models_r%d.meta.json" % k)
    if os.path.exists(out_npz):
        raise RuntimeError("Refusing overwrite: " + out_npz)
    cw = [p.detach().numpy() for p in cnet.parameters()]
    np.savez(out_npz,
             cW1=cw[0], cb1=cw[1], cW2=cw[2], cb2=cw[3],
             xmu=xmu, xsd=xsd, tmu=tmu, tsd=tsd, dmu=dmu, dsd=dsd,
             pxmu=prior["pxmu"], pxsd=prior["pxsd"], ptmu=prior["ptmu"],
             ptsd=prior["ptsd"], pdmu=prior["pdmu"], pdsd=prior["pdsd"])
    meta = dict(task="2.4 DAgger round %d corrector (aggregate train)" % k,
                sigma=SIG, h=16, epochs=EPOCHS, lr=LR, batch=BATCH,
                n_train_windows=int(len(X0tr)), n_files=len(srcs),
                sources=[dict(path=p, n_windows=n) for p, n in srcs],
                report=report,
                input_sha256={p: sha256_file(p) for p, _ in srcs},
                train_script_sha256=sha256_file(__file__),
                honesty="DAgger imitation, no RL; noise prior a=0; aggregate of "
                        "healthy corpus train + rollout r1..r%d; thresholds fixed "
                        "in protocol" % k)
    with open(out_meta, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print("### saved %s" % out_npz, flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
