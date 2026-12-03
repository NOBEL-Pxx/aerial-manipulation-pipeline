# -*- coding: utf-8 -*-
"""w7_2p4_train_0deg.py -- 0° 构型修正器重训（与 w7_2p4_train.py 逐字同配方，仅语料可参数化）

原训练器：`w7_2p4_train.py`（SHA `445a4cd6…`，与 `results/w7_2p4_corr/models_r3.meta.json` 的
`train_script_sha256` 逐位一致）。本文件**只把语料路径/seed 列表/输出路径参数化**，
PriorNet 结构、σ=0.5、400 epochs、Adam 1e-3、batch 256、统计公式（xsd 下限 1e-2、tgt/du 下限 1e-6、
cond ±5 裁剪）、导出 schema（含 px*/pt*/pd* 借 prior）全部与原文一致。

protocol：results/w7_2p4b_60hz_0deg_retrain/protocol.md
- R 臂：0° 健康语料（5401–5408），val/held = 5409–5410 / 5411–5412；
- M 臂：90° 健康（5201–5208）+ 0° 健康（5401–5408），val/held 同 0°。

偏差（如实记）：0° 的 DAgger rollout 窗**尚未采集**，所以 R 臂是「0° 健康 only」、M 臂是
「90° 健康 + 0° 健康」——协议里写的「0° DAgger」这一块本轮缺失，结果里会写明。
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
PRIOR_NPZ = os.path.join(BASE, "results", "w7_threeway_2p2b", "models.npz")
N = 8
SIG = 0.5
EPOCHS = 400
LR = 1e-3
BATCH = 256


class PriorNet(nn.Module):
    def __init__(self, h=16):
        self_h = h
        super().__init__()
        self.net = nn.Sequential(nn.Linear(76 + 48, h), nn.ReLU(), nn.Linear(h, 48))

    def forward(self, cond, a):
        return self.net(torch.cat([cond, a], dim=-1))


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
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


def load_seeds(root, seeds):
    X0s, Tgts, Uds, srcs = [], [], [], []
    for s in seeds:
        p = os.path.join(root, "seed_%d" % s, "windows.npz")
        X0, Tgt, Ud, n = load_npz(p)
        X0s.append(X0)
        Tgts.append(Tgt)
        Uds.append(Ud)
        srcs.append((p, n))
    return np.concatenate(X0s), np.concatenate(Tgts), np.concatenate(Uds), srcs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True, help="输出 tag，例如 r0deg / m0deg")
    ap.add_argument("--corpora", required=True,
                    help="逗号分隔的 root:seed-range，例如 "
                         "results/w7_2p2b_corpus_0deg:5401-5408")
    ap.add_argument("--val", required=True, help="val root:seeds，例如 results/...:5409-5410")
    ap.add_argument("--held", required=True, help="held root:seeds")
    ap.add_argument("--out", required=True, help="输出目录（新目录，拒绝覆盖）")
    args = ap.parse_args()

    torch.manual_seed(0)
    np.random.seed(0)
    print("### 0deg train tag=%s corpora=%s" % (args.tag, args.corpora), flush=True)

    def parse_spec(spec):
        root, rng = spec.rsplit(":", 1)
        a, b = rng.split("-")
        seeds = list(range(int(a), int(b) + 1))
        return os.path.join(BASE, root.replace("/", os.sep)), seeds

    X0s, Tgts, Uds, srcs = [], [], [], []
    for spec in args.corpora.split(","):
        root, seeds = parse_spec(spec.strip())
        X0, Tgt, Ud, ss = load_seeds(root, seeds)
        X0s.append(X0)
        Tgts.append(Tgt)
        Uds.append(Ud)
        srcs.extend(ss)
    X0tr = np.concatenate(X0s)
    Tgttr = np.concatenate(Tgts)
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

    cond_tr = make_cond(X0tr, Tgttr)
    du_tr = make_du(Udtr)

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
    for name, spec in (("val", args.val), ("held", args.held)):
        root, seeds = parse_spec(spec)
        X0v, Tgv, Udv, _ = load_seeds(root, seeds)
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
        report[name] = dict(mse_std=mse, rmse_rad=rmse_rad, seeds=seeds, root=root)
        print("### %s %s: MSE_std=%.6f RMSE_rad=%.6f" % (args.tag, name, mse, rmse_rad),
              flush=True)

    prior = np.load(PRIOR_NPZ)
    out_dir = os.path.join(BASE, args.out.replace("/", os.sep))
    os.makedirs(out_dir, exist_ok=True)
    out_npz = os.path.join(out_dir, "models_%s.npz" % args.tag)
    out_meta = os.path.join(out_dir, "models_%s.meta.json" % args.tag)
    if os.path.exists(out_npz):
        raise RuntimeError("Refusing overwrite: " + out_npz)
    cw = [p.detach().numpy() for p in cnet.parameters()]
    np.savez(out_npz,
             cW1=cw[0], cb1=cw[1], cW2=cw[2], cb2=cw[3],
             xmu=xmu, xsd=xsd, tmu=tmu, tsd=tsd, dmu=dmu, dsd=dsd,
             pxmu=prior["pxmu"], pxsd=prior["pxsd"], ptmu=prior["ptmu"],
             ptsd=prior["ptsd"], pdmu=prior["pdmu"], pdsd=prior["pdsd"])
    meta = dict(task="0deg retrain %s (same recipe as w7_2p4_train.py, corpus swapped)" % args.tag,
                sigma=SIG, h=16, epochs=EPOCHS, lr=LR, batch=BATCH,
                n_train_windows=int(len(X0tr)), n_files=len(srcs),
                corpora=args.corpora, val=args.val, held=args.held,
                sources=[dict(path=p, n_windows=n) for p, n in srcs],
                report=report,
                input_sha256={p: sha256_file(p) for p, _ in srcs},
                provenance=dict(base_trainer="w7_2p4_train.py",
                                base_trainer_sha256="445a4cd6e96384314960991e1e5bde483569cd0e216b239e5949b5df4082cb6a",
                                this_script_sha256=sha256_file(__file__),
                                model_sha256=sha256_file(out_npz)),
                deviation=("0deg DAgger rollout windows not collected yet: R arm = 0deg healthy only, "
                           "M arm = 90deg healthy + 0deg healthy (no DAgger component)"),
                honesty="DAgger-style imitation, no RL; noise prior a=0; recipe identical to "
                        "w7_2p4_train.py except corpus/seed lists")
    with open(out_meta, "w", encoding="utf-8") as fh:
        json.dump(meta, fh, ensure_ascii=False, indent=2)
    print("### saved %s" % out_npz, flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
