# -*- coding: utf-8 -*-
"""oswam_round1_repro.py -- round1 的确定性复现件（只写 runs/round1_repro/，不碰 result.json）

目的（Judger 2026-11-09）：round1 只留了 result.json，没存权重、没存逐窗预测，**无法从数组独立复算**。
本脚本重跑同一条确定性训练（seed=0），把交付缺口补齐：

  runs/round1_repro/weights.npz            共享权重（A1/A2/A3 同一权重）+ 全部标准化参数
  runs/round1_repro/preds_A1.npz           pred/truth 逐窗（6 seed × 600 窗 × 8 × 12）
  runs/round1_repro/preds_A2.npz
  runs/round1_repro/preds_A3_K5.npz
  runs/round1_repro/preds_A3_K10.npz
  runs/round1_repro/repro_report.json      per-seed r2 与 round1 的逐位比较
  runs/round1_repro/oswam_round1_train.py  归档（只复制，不改原件）
  runs/round1_repro/oswam_round1_prepare.py
  runs/round1_repro/RUN_SHA.txt

训练超参、RNG 调用序列、数据切片、标准化全部与 `oswam_round1_train.py` 逐行一致
（直接 import 它的 TCondPriorNet / slices / delta_r2，避免结构漂移）。
**不改 `result.json`、不改任何已签件**；这是复现件，不占 round2 的训练名额。
"""
from __future__ import annotations

import hashlib
import json
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import torch

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
OUT = BASE / "results" / "oswam_round1"
RUN = OUT / "runs" / "round1_repro"
sys.path.insert(0, str(BASE))
sys.path.insert(0, CORE)

# 复用 round1 的实现，杜绝结构漂移（import 只执行模块级定义，main() 在 __main__ 守卫内）
from oswam_round1_train import (  # noqa: E402
    TCondPriorNet, slices, delta_r2, load_npz, N, BODY,
)

TRAIN_SEEDS = (1106, 1107)
TRAIN_CONFIGS = list(range(40))
HELDOUT_SEEDS = (3906, 3907, 3908, 3909, 3910, 3911)
EPOCHS, LR, BATCH, H = 400, 1e-3, 256, 16
SIGMA_LO, SIGMA_HI, SIG_R = 0.05, 1.0, 0.5
N_OUT = N * 12


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def main() -> int:
    RUN.mkdir(parents=True, exist_ok=True)
    t_start = time.perf_counter()
    torch.manual_seed(0)
    np.random.seed(0)

    # ---------- 数据与标准化（与 round1 同序） ----------
    tr_obs, tr_cmd, tr_a = [], [], []
    for s in TRAIN_SEEDS:
        z = load_npz(BASE / "results" / "causal_yaw90_e2" / ("seed_%d" % s) / "long_steps.npz")
        sel = np.isin(z["metadata"][:, 0], TRAIN_CONFIGS)
        o, c, a = slices(z)
        tr_obs.append(o[sel]); tr_cmd.append(c[sel]); tr_a.append(a[sel])
    X = np.concatenate(tr_obs); Cmd = np.concatenate(tr_cmd); A = np.concatenate(tr_a)
    W = len(X)
    xmu, xsd = X.mean(0), X.std(0).clip(1e-2)
    cmu, csd = Cmd.reshape(-1, 6).mean(0), Cmd.reshape(-1, 6).std(0).clip(1e-6)
    ymu, ysd = A.reshape(-1, 12).mean(0), A.reshape(-1, 12).std(0).clip(1e-6)
    cond_tr = np.concatenate([(X - xmu) / xsd,
                              ((Cmd - cmu) / csd).reshape(W, -1)], axis=1).astype(np.float32)
    a_tr = ((A - ymu) / ysd).reshape(W, N_OUT).astype(np.float32)

    # ---------- 训练（RNG 调用顺序与 round1 完全一致） ----------
    net = TCondPriorNet(H)
    n_params = int(sum(p.numel() for p in net.parameters()))
    opt = torch.optim.Adam(net.parameters(), lr=LR)
    Tcond = torch.from_numpy(cond_tr)
    A_t = torch.from_numpy(a_tr)
    rng = np.random.RandomState(0)
    t_tr0 = time.perf_counter()
    for ep in range(EPOCHS):
        net.train()
        sig = rng.uniform(SIGMA_LO, SIGMA_HI, size=W).astype(np.float32)
        eps = rng.randn(W, N_OUT).astype(np.float32)
        z0 = torch.from_numpy(sig[:, None] * eps)
        vt = torch.from_numpy((a_tr - sig[:, None] * eps) / sig[:, None])
        tvec = torch.from_numpy(sig)
        perm = torch.randperm(W)
        for i in range(0, W, BATCH):
            b = perm[i:i + BATCH]
            loss = ((net(Tcond[b], z0[b], tvec[b]) - vt[b]) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
        if ep % 100 == 0 or ep == EPOCHS - 1:
            print("  epoch %3d loss=%.6e" % (ep, float(loss.detach())), flush=True)
    train_wall = time.perf_counter() - t_tr0
    net.eval()

    # 权重落盘
    sd = {k: v.detach().cpu().numpy() for k, v in net.state_dict().items()}
    np.savez(RUN / "weights.npz",
             **{"w_" + k.replace(".", "_"): v for k, v in sd.items()},
             xmu=xmu, xsd=xsd, cmu=cmu, csd=csd, ymu=ymu, ysd=ysd,
             n_params=np.array([n_params]), epochs=np.array([EPOCHS]), h=np.array([H]))

    # ---------- 推理（与 round1 同式） ----------
    from w7_oswam_2p1 import fit_corrected_prior, causal_prior_vec  # noqa: E402
    assets = fit_corrected_prior(list(TRAIN_SEEDS), TRAIN_CONFIGS)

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

    arms = ["A1", "A2", "A3_K5", "A3_K10"]
    preds = {k: [] for k in arms}
    truths, seeds_arr = [], []
    for sd_ in HELDOUT_SEEDS:
        z = load_npz(BASE / "results" / "w7_heldout" / ("seed_%d" % sd_) / "long_steps.npz")
        schema = json.loads((BASE / "results" / "w7_heldout" / ("seed_%d" % sd_) / "schema.json")
                            .read_text(encoding="utf-8"))
        obs, cmd, a_true = slices(z)
        cond = cond_of(obs, cmd)
        ctx = np.stack([np.array([1.0, *schema["conditions"][int(m)]["target"][:5],
                                  schema["conditions"][int(m)]["height"]]) for m in z["metadata"][:, 0]])
        ud = z["applied_target"][:, 0:N] - z["factual_applied_target"][:, 0:N]
        prior = np.stack([causal_prior_vec(assets, ctx[i], ud[i]) for i in range(len(obs))])
        prior_std = ((prior - ymu) / ysd).reshape(len(obs), -1).astype(np.float32)
        eps = np.random.RandomState(0).randn(len(obs), N_OUT).astype(np.float32)
        out = {"A1": one_step(cond, prior_std, eps), "A2": one_step(cond, None, eps),
               "A3_K5": k_step(cond, eps, 5), "A3_K10": k_step(cond, eps, 10)}
        for k in arms:
            preds[k].append(out[k])
        truths.append(a_true); seeds_arr.append(sd_)

    per_seed = {k: [] for k in arms}
    for k in arms:
        P = np.stack(preds[k]); T = np.stack(truths)
        np.savez(RUN / ("preds_%s.npz" % k), pred=P, truth=T,
                 seeds=np.array(seeds_arr), epochs=np.array([EPOCHS]))
        per_seed[k] = [float(delta_r2(P[i], T[i])) for i in range(len(seeds_arr))]

    # ---------- 与 round1 逐位比较 ----------
    r1 = json.loads((OUT / "result.json").read_text(encoding="utf-8"))
    cmp = {}
    for k in arms:
        r1_seed = r1["arms"][k]["r2_per_seed"]
        d = [abs(float(a) - float(b)) for a, b in zip(per_seed[k], r1_seed)]
        cmp[k] = {"round1_per_seed": [float(x) for x in r1_seed],
                  "repro_per_seed": per_seed[k],
                  "max_abs_diff": float(max(d)),
                  "bit_equal": bool(max(d) == 0.0),
                  "mean_round1": float(r1["arms"][k]["r2_mean"]),
                  "mean_repro": float(np.mean(per_seed[k]))}
    all_eq = all(v["bit_equal"] for v in cmp.values())

    # ---------- 归档脚本 + RUN_SHA ----------
    for name in ("oswam_round1_train.py", "oswam_round1_prepare.py"):
        shutil.copy2(BASE / name, RUN / name)
    report = {
        "what": "round1 确定性复现件（Judger 要求：权重+逐窗预测，使 ΔR² 可数组级复算）",
        "determinism": {"torch_seed": 0, "np_seed": 0, "epochs": EPOCHS, "batch": BATCH,
                        "params": n_params, "train_wall_s": float(train_wall),
                        "total_wall_s": time.perf_counter() - t_start},
        "round1_result_json": {"path": "results/oswam_round1/result.json",
                               "sha256": sha256(OUT / "result.json"),
                               "bytes": (OUT / "result.json").stat().st_size,
                               "note": "只读比较，未改动一个字节"},
        "per_arm": cmp,
        "all_bit_equal": bool(all_eq),
        "files": {p.name: {"bytes": p.stat().st_size, "sha256": sha256(p)}
                  for p in sorted(RUN.glob("*")) if p.is_file()},
    }
    rp = RUN / "repro_report.json"
    rp.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    # 复现后再算一次各文件 SHA（含刚写的 report）
    files = {p.name: {"bytes": p.stat().st_size, "sha256": sha256(p)}
             for p in sorted(RUN.glob("*")) if p.is_file()}
    report["files"] = files
    rp.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    (RUN / "RUN_SHA.txt").write_text(
        "\n".join(["round1_repro（复现件，不占 round2 名额）",
                   "train %s %d B %s" % ("oswam_round1_train.py",
                                         (BASE / "oswam_round1_train.py").stat().st_size,
                                         sha256(BASE / "oswam_round1_train.py")),
                   "repro_script %d B %s" % (Path(__file__).stat().st_size, sha256(Path(__file__).resolve())),
                   "all_bit_equal=%s" % all_eq] + ["%s %d B %s" % (n, v["bytes"], v["sha256"])
                                                   for n, v in files.items()]) + "\n",
        encoding="utf-8")

    print()
    for k in arms:
        print("%-7s round1=%s  repro=%s  max|diff|=%.3e  bit_equal=%s"
              % (k, ["%.6f" % v for v in cmp[k]["round1_per_seed"]],
                 ["%.6f" % v for v in cmp[k]["repro_per_seed"]], cmp[k]["max_abs_diff"],
                 cmp[k]["bit_equal"]))
    print("[ALL_BIT_EQUAL]", all_eq)
    for p in sorted(RUN.glob("*")):
        print("  %-28s %8d B  %s" % (p.name, p.stat().st_size, sha256(p)))
    return 0 if all_eq else 3


if __name__ == "__main__":
    raise SystemExit(main())
