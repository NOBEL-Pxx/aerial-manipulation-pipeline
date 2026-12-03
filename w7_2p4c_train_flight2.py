# -*- coding: utf-8 -*-
"""w7_2p4c_train_flight2.py -- 2.4c 修订 5：r3f2 训练（disturbance-hold 聚合）

协议：results/w7_2p4c_suite/protocol.md 修订 5（预注册）。
- 训练集 = 2.2b 健康语料（5201–5208）+ 2.4 DAgger r1–r3（5301–5324）
  + flight-hold（5351–5358）+ **disturbance-hold（5361–5372）**；
  统计聚合集新算（xsd 下限 1e-2、tgt/du 下限 1e-6），cond ±5 裁剪。
- 同架构/超参（σ_r=0.5、400 ep、Adam 1e-3、batch 256、seed 0）。
- 输出（拒绝覆盖）：results/w7_2p4c_suite/models_r3f2.npz + meta。
"""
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
DIST = os.path.join(BASE, "results", "w7_2p4c_suite", "hold2")
OUT = os.path.join(BASE, "results", "w7_2p4c_suite")
HEALTHY_TRAIN = [5201, 5202, 5203, 5204, 5205, 5206, 5207, 5208]
FLIGHT_SEEDS = [5351, 5352, 5353, 5354, 5355, 5356, 5357, 5358]
HOLD2_SEEDS = list(range(5361, 5381))   # hold2: 5361-5372 扰动稳态 + 5373-5380 机动
VAL_SEEDS = [5209, 5210]
HELD_SEEDS = [5211, 5212]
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
    assert len(X0) >= min_windows, "too few windows: " + path
    return X0, Tgt, Ud, len(X0)


def main():
    torch.manual_seed(0)
    np.random.seed(0)
    print("### r3f2 train: aggregate load", flush=True)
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
        p = os.path.join(DIST, "seed_%d" % s, "windows.npz")
        X0, Tgt, Ud, n = load_npz(p)
        X0s.append(X0); Tgts.append(Tgt); Uds.append(Ud); srcs.append((p, n))
    X0tr = np.concatenate(X0s); Tgttr = np.concatenate(Tgts)
    Udtr = np.concatenate(Uds)
    print("### train windows=%d from %d files" % (len(X0tr), len(srcs)), flush=True)

    xmu, xsd = X0tr.mean(0), X0tr.std(0).clip(1e-2)
    tmu, tsd = Tgttr.reshape(-1, 48).mean(0), Tgttr.reshape(-1, 48).std(0).clip(1e-6)
    dmu, dsd = Udtr.reshape(-1, 48).mean(0), Udtr.reshape(-1, 48).std(0).clip(1e-6)

    def make_cond(X0, Tgt):
        c = np.concatenate([(X0 - xmu) / xsd,
                            (Tgt.reshape(len(Tgt), -1) - tmu) / tsd], axis=1)
        return np.clip(c, -5.0, 5.0).astype(np.float32)

    def make_du(Ud):
        return ((Ud.reshape(len(Ud), -1) - dmu) / dsd).astype(np.float32)

    cond_tr, du_tr = make_cond(X0tr, Tgttr), make_du(Udtr)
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

    report = {}
    for name, seeds in (("val", VAL_SEEDS), ("held", HELD_SEEDS)):
        X0v, Tgv, Udv = [], [], []
        for s in seeds:
            X0, Tgt, Ud, _ = load_npz(os.path.join(CORPUS, "seed_%d" % s,
                                                   "windows.npz"))
            X0v.append(X0); Tgv.append(Tgt); Udv.append(Ud)
        cv = make_cond(np.concatenate(X0v), np.concatenate(Tgv))
        dv = make_du(np.concatenate(Udv))
        with torch.no_grad():
            Tc = torch.from_numpy(cv)
            Yc = torch.from_numpy(dv)
            torch.manual_seed(1234)
            eps = torch.randn(len(Tc), 48)
            z = SIG * eps
            a_hat = z - SIG * cnet(Tc, z)
            mse = ((a_hat - Yc) ** 2).mean().item()
        rmse_rad = float(np.sqrt(np.mean(
            ((a_hat.numpy() * dsd + dmu)
             - np.concatenate(Udv).reshape(-1, 48)) ** 2)))
        report[name] = dict(mse_std=mse, rmse_rad=rmse_rad)
        print("### r3f2 %s: corrector MSE_std=%.6f RMSE_rad=%.6f"
              % (name, mse, rmse_rad), flush=True)

    out_npz = os.path.join(OUT, "models_r3f2.npz")
    out_meta = os.path.join(OUT, "models_r3f2.meta.json")
    if os.path.exists(out_npz):
        raise RuntimeError("Refusing overwrite: " + out_npz)
    cw = [p.detach().numpy() for p in cnet.parameters()]
    np.savez(out_npz, cW1=cw[0], cb1=cw[1], cW2=cw[2], cb2=cw[3],
             xmu=xmu, xsd=xsd, tmu=tmu, tsd=tsd, dmu=dmu, dsd=dsd)
    meta = dict(task="r3f2: disturbance-hold DAgger round (protocol rev5)",
                sigma=SIG, h=16, epochs=EPOCHS, lr=LR, batch=BATCH,
                n_train_windows=int(len(X0tr)), n_files=len(srcs),
                sources=[dict(path=p, n_windows=n) for p, n in srcs],
                report=report,
                input_sha256={p: sha256_file(p) for p, _ in srcs},
                train_script_sha256=sha256_file(__file__),
                honesty="disturbance-hold windows only from disturbance steady-"
                        "state hold rollouts with P-feedback hold expert; "
                        "criteria unchanged")
    with open(out_meta, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print("### saved %s" % out_npz, flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
