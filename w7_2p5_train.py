# -*- coding: utf-8 -*-
"""w7_2p5_train.py -- 2.5 数据效率「健康语料子集模型」训练器

协议：results/w7_2p5_prior_ablation/protocol.md（冻结 SHA f0b9cf94…，§3.1）。
- 每个预算 N∈{1,2,4,8} 用 w7_2p2b_corpus 顺序前 N seeds（5201..5201+N-1，
  360·N 窗，**不含 DAgger 窗**）训练一个共享修正器；
- 训练口径 = 2.4b 同款（噪声先验一步流匹配 σ_r=0.5、PriorNet 76+48->16->48、
  400 ep、Adam 1e-3、batch 256、seed 0；xsd 下限 1e-2、tgt/du 下限 1e-6、
  cond ±5 裁剪——w7_2p4_train.py 逐行同口径）；
- 输出（拒绝覆盖）：results/w7_2p5_prior_ablation/models_b{N}.npz + .meta.json。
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
PRIOR_NPZ = os.path.join(BASE, "results", "w7_threeway_2p2b", "models.npz")
OUT = os.path.join(BASE, "results", "w7_2p5_prior_ablation")
HEALTHY = [5201, 5202, 5203, 5204, 5205, 5206, 5207, 5208]
BUDGETS = [1, 2, 4, 8]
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


def load_npz(path):
    z = np.load(path)
    X0 = z["X0"].astype(np.float64)
    Tgt = z["Tgt"].astype(np.float64)
    Ud = z["Ud"].astype(np.float64)
    assert X0.shape[1:] == (28,) and Tgt.shape[1:] == (8, 6) \
        and Ud.shape[1:] == (8, 6), "schema mismatch: " + path
    return X0, Tgt, Ud


def main():
    budget = int(sys.argv[1]) if len(sys.argv) > 1 else None
    assert budget in BUDGETS, "usage: w7_2p5_train.py <1|2|4|8>"
    torch.manual_seed(0)
    np.random.seed(0)
    seeds = HEALTHY[:budget]
    X0s, Tgts, Uds, srcs = [], [], [], []
    for s in seeds:
        p = os.path.join(CORPUS, "seed_%d" % s, "windows.npz")
        X0, Tgt, Ud = load_npz(p)
        X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud)
        srcs.append((p, len(X0)))
    X0tr = np.concatenate(X0s)
    Tgttr = np.concatenate(Tgts)
    Udtr = np.concatenate(Uds)
    print("### budget N=%d: windows=%d from %d files" %
          (budget, len(X0tr), len(srcs)), flush=True)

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

    cnet = PriorNet(h=16)
    opt = torch.optim.Adam(cnet.parameters(), lr=LR)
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
            opt.zero_grad()
            loss.backward()
            opt.step()
    cnet.eval()

    report = {}
    for name, sds in (("val", VAL_SEEDS), ("held", HELD_SEEDS)):
        X0v, Tgtv, Udv = load_npz(os.path.join(CORPUS, "seed_%d" % sds[0],
                                               "windows.npz"))
        for s in sds[1:]:
            x0, tg, ud = load_npz(os.path.join(CORPUS, "seed_%d" % s,
                                               "windows.npz"))
            X0v = np.concatenate([X0v, x0]); Tgtv = np.concatenate([Tgtv, tg])
            Udv = np.concatenate([Udv, ud])
        cv = make_cond(X0v, Tgtv)
        dv = make_du(Udv)
        with torch.no_grad():
            Tc = torch.from_numpy(cv)
            torch.manual_seed(1234)
            eps = torch.randn(len(Tc), 48)
            z = SIG * eps
            a_hat = z - SIG * cnet(Tc, z)
            mse = ((a_hat - torch.from_numpy(dv)) ** 2).mean().item()
        rmse_rad = float(np.sqrt(np.mean(
            ((a_hat.numpy() * dsd + dmu) - Udv.reshape(len(Udv), -1)) ** 2)))
        report[name] = dict(mse_std=mse, rmse_rad=rmse_rad)
        print("### budget %d %s: corrector MSE_std=%.6f RMSE_rad=%.6f"
              % (budget, name, mse, rmse_rad), flush=True)

    prior = np.load(PRIOR_NPZ)   # 只借 px* 统计保持 schema 一致
    out_npz = os.path.join(OUT, "models_b%d.npz" % budget)
    out_meta = os.path.join(OUT, "models_b%d.meta.json" % budget)
    if os.path.exists(out_npz):
        raise RuntimeError("Refusing overwrite: " + out_npz)
    cw = [p.detach().numpy() for p in cnet.parameters()]
    np.savez(out_npz, cW1=cw[0], cb1=cw[1], cW2=cw[2], cb2=cw[3],
             xmu=xmu, xsd=xsd, tmu=tmu, tsd=tsd, dmu=dmu, dsd=dsd,
             pxmu=prior["pxmu"], pxsd=prior["pxsd"], ptmu=prior["ptmu"],
             ptsd=prior["ptsd"], pdmu=prior["pdmu"], pdsd=prior["pdsd"])
    meta = dict(task="2.5 data-efficiency budget corrector N=%d" % budget,
                sigma=SIG, h=16, epochs=EPOCHS, lr=LR, batch=BATCH,
                n_train_windows=int(len(X0tr)), seeds=seeds,
                sources=[dict(path=p, n_windows=n) for p, n in srcs],
                report=report,
                input_sha256={p: sha256_file(p) for p, _ in srcs},
                train_script_sha256=sha256_file(__file__),
                honesty="healthy corpus subset only (no DAgger windows); "
                        "2.4b trainer conventions verbatim")
    with open(out_meta, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print("### saved %s" % out_npz, flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
