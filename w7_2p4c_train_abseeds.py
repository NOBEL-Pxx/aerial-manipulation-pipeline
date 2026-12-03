# -*- coding: utf-8 -*-
"""w7_2p4c_train_abseeds.py -- Demon-C：参数化训练 seed 的 FM/MSE 修正器

- --kind {fm,mse}：fm = 流匹配修正器（同 r3f2 训练器）；mse = 同容量纯 MSE 回归。
- --seed k：torch/numpy seed 与输出名 models_{kind}_s{k}.npz。
- 数据与超参与 r3f2/models_mse 完全一致（健康+DAgger+flight+hold2，14400 窗）。
- 输出拒绝覆盖。
"""
import argparse
import hashlib
import json
import os

import numpy as np
import torch
import torch.nn as nn

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
CORPUS = os.path.join(BASE, "results", "w7_2p2b_corpus")
ROLL = os.path.join(BASE, "results", "w7_2p4_corr", "rollout")
FLIGHT = os.path.join(BASE, "results", "w7_2p4c_suite", "flight_hold")
HOLD2 = os.path.join(BASE, "results", "w7_2p4c_suite", "hold2")
OUT = os.path.join(BASE, "results", "w7_2p4c_suite")
HEALTHY_TRAIN = [5201, 5202, 5203, 5204, 5205, 5206, 5207, 5208]
FLIGHT_SEEDS = [5351, 5352, 5353, 5354, 5355, 5356, 5357, 5358]
HOLD2_SEEDS = list(range(5361, 5381))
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
    assert len(X0) >= 30, "too few windows: " + path
    return X0, Tgt, Ud, len(X0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kind", required=True, choices=["fm", "mse"])
    ap.add_argument("--seed", type=int, required=True)
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    np.random.seed(a.seed)
    out_npz = os.path.join(OUT, "models_%s_s%d.npz" % (a.kind, a.seed))
    out_meta = os.path.join(OUT, "models_%s_s%d.meta.json" % (a.kind, a.seed))
    if os.path.exists(out_npz):
        raise RuntimeError("Refusing overwrite: " + out_npz)
    print("### abseeds train kind=%s seed=%d" % (a.kind, a.seed), flush=True)

    X0s, Tgts, Uds, srcs = [], [], [], []
    for s in HEALTHY_TRAIN:
        p = os.path.join(CORPUS, "seed_%d" % s, "windows.npz")
        X0, Tgt, Ud, n = load_npz(p)
        X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud); srcs.append((p, n))
    for r in (1, 2, 3):
        for s in range(5301 + (r - 1) * 8, 5301 + (r - 1) * 8 + 8):
            p = os.path.join(ROLL, "r%d" % r, "seed_%d" % s, "windows.npz")
            X0, Tgt, Ud, n = load_npz(p)
            X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud); srcs.append((p, n))
    for s in FLIGHT_SEEDS:
        p = os.path.join(FLIGHT, "seed_%d" % s, "windows.npz")
        X0, Tgt, Ud, n = load_npz(p)
        X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud); srcs.append((p, n))
    for s in HOLD2_SEEDS:
        p = os.path.join(HOLD2, "seed_%d" % s, "windows.npz")
        X0, Tgt, Ud, n = load_npz(p)
        X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud); srcs.append((p, n))
    X0tr = np.concatenate(X0s); Tgttr = np.concatenate(Tgts)
    Udtr = np.concatenate(Uds)

    xmu, xsd = X0tr.mean(0), X0tr.std(0).clip(1e-2)
    tmu, tsd = Tgttr.reshape(-1, 48).mean(0), Tgttr.reshape(-1, 48).std(0).clip(1e-6)
    dmu, dsd = Udtr.reshape(-1, 48).mean(0), Udtr.reshape(-1, 48).std(0).clip(1e-6)
    cond = np.clip(np.concatenate([(X0tr - xmu) / xsd,
                                   (Tgttr.reshape(len(Tgttr), -1) - tmu) / tsd],
                                  axis=1), -5.0, 5.0).astype(np.float32)
    du = ((Udtr.reshape(len(Udtr), -1) - dmu) / dsd).astype(np.float32)

    net = PriorNet(h=16)
    opt = torch.optim.Adam(net.parameters(), lr=LR)
    T = torch.from_numpy(cond)
    Yt = torch.from_numpy(du)
    zero = torch.zeros(len(T), 48)
    for ep in range(EPOCHS):
        net.train()
        perm = torch.randperm(len(T))
        for i in range(0, len(T), BATCH):
            b = perm[i:i + BATCH]
            if a.kind == "fm":
                eps = torch.randn(len(b), 48)
                z = SIG * eps
                v_tgt = (z - Yt[b]) / SIG
                loss = ((net(T[b], z) - v_tgt) ** 2).mean()
            else:
                loss = ((net(T[b], zero[:len(b)]) - Yt[b]) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
    net.eval()
    cw = [p.detach().numpy() for p in net.parameters()]
    extra = dict(kind=np.array([a.kind])) if a.kind == "mse" else dict()
    np.savez(out_npz, cW1=cw[0], cb1=cw[1], cW2=cw[2], cb2=cw[3],
             xmu=xmu, xsd=xsd, tmu=tmu, tsd=tsd, dmu=dmu, dsd=dsd, **extra)
    meta = dict(task="Demon-C abseeds: kind=%s seed=%d" % (a.kind, a.seed),
                kind=a.kind, train_seed=a.seed, epochs=EPOCHS, lr=LR, batch=BATCH,
                n_train_windows=int(len(T)), n_files=len(srcs),
                sources=[dict(path=p, n_windows=n) for p, n in srcs],
                train_script_sha256=sha256_file(__file__))
    with open(out_meta, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print("### saved %s" % out_npz, flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
