# -*- coding: utf-8 -*-
"""oswam_round2_train.py -- round2（v4.2）：只改训练配方，判据/数据/三臂/容差一字不动

预注册：results/oswam_round1/PREREG_v4_2.md（6,385 B / 8744E8D0…），Judger A–E 复审「开」。
唯一改动 = 训练配方：
  损失  L = Σ_i w(σ_i)‖v_θ(z_i,cond_i,σ_i) − (a_i−z_i)/σ_i‖² / Σ_i w(σ_i)，w(σ)=σ²
        （归一化加权；不用 mean(w·e²)。loss 量级 ≈0.1425×round1 的 mean(e²)，记录不补偿，LR 不动）
  epoch 固定网格 {400,800,1600,3200} 各训一次，按 **val 1108 configs 0–39（480 窗）** 的
        ΔR²(A2, ε seed=0) 选最高者；不用在线早停。
  留出 3906–3911 **只在选型之后碰一次**。

闸门（四个全过才训练）：data_sha_v4_2.json 与盘一致 + 语料重哈希 + slice_check 沿用核对 + 正号自检。
额外：nesting 检查——3200 轮那次在 400/800/1600 处快照，与三个独立训练的权重比哈希，
      证明「四次训练是同一条轨迹前缀」，不是四个不同初始化的模型。

交付：runs/round2/{weights_ep*.npz, val_preds_ep*.npz, preds_*.npz, RUN_SHA.txt}
      + result_round2.json（不覆盖 round1 的 result.json）
用法：python -X utf8 oswam_round2_train.py
"""
from __future__ import annotations

import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
OUT = BASE / "results" / "oswam_round1"
RUN = OUT / "runs" / "round2"
E2 = BASE / "results" / "causal_yaw90_e2"
HO = BASE / "results" / "w7_heldout"
sys.path.insert(0, str(BASE))
sys.path.insert(0, CORE)

from oswam_round1_train import (  # noqa: E402
    TCondPriorNet, slices, delta_r2, load_npz, sign_selftest, N, BODY,
)

TRAIN_SEEDS = (1106, 1107)
TRAIN_CONFIGS = list(range(40))
VAL_SEED = 1108
VAL_CONFIGS = list(range(40))
HELDOUT_SEEDS = (3906, 3907, 3908, 3909, 3910, 3911)
EPOCH_GRID = (400, 800, 1600, 3200)
LR, BATCH, H = 1e-3, 256, 16
SIGMA_LO, SIGMA_HI, SIG_R = 0.05, 1.0, 0.5
KS = (5, 10)
EPS_SEEDS = (0, 1, 2, 3, 4)
TOL_MAIN, TOL_SECONDARY = 0.02, 0.01
N_OUT = N * 12
SLICE_CHECK_SHA = "21CAF3CFC87BA4B20F5E6BCA7F8BB9FC31044D89ABDD7B67389BFD4BC3F65B8D"


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


# ---------------------------------------------------------------- 闸门
def gate() -> dict:
    p42 = OUT / "data_sha_v4_2.json"
    p41 = OUT / "data_sha.json"
    psc = OUT / "slice_check.json"
    d42 = json.loads(p42.read_text(encoding="utf-8"))
    d41 = json.loads(p41.read_text(encoding="utf-8"))
    sc = json.loads(psc.read_text(encoding="utf-8"))

    # 1) v4.2 pin 逐条对盘
    bad, missing = [], []
    for rel, ent in d42.get("files", {}).items():
        p = BASE / rel
        if not p.exists():
            missing.append(rel); continue
        if sha256(p) != ent.get("sha256") or p.stat().st_size != ent.get("bytes"):
            bad.append(rel)
    # 2) 语料重哈希（round1 那份仍须成立）
    bad41 = []
    for rel, ent in d41.get("files", {}).items():
        p = BASE / rel
        if not p.exists() or sha256(p) != ent.get("sha256"):
            bad41.append(rel)
    # 3) slice_check 沿用核对（hexdigest 返回小写，常量按大写写死 → 统一小写比较）
    sc_ok = sha256(psc).lower() == SLICE_CHECK_SHA.lower()
    sc_pin_ok = sc.get("data_sha_json", {}).get("sha256") == sha256(p41)
    # 4) 正号自检
    st = sign_selftest()

    rec = {
        "data_sha_v4_2": {"path": "results/oswam_round1/data_sha_v4_2.json",
                          "sha256": sha256(p42), "bytes": p42.stat().st_size,
                          "entries": len(d42.get("files", {})),
                          "mismatched": bad, "missing": missing},
        "data_sha_round1": {"sha256": sha256(p41), "bytes": p41.stat().st_size,
                            "entries": len(d41.get("files", {})), "mismatched": bad41},
        "slice_check": {"sha256": sha256(psc), "bytes": psc.stat().st_size,
                        "sha_matches_round1": bool(sc_ok),
                        "pins_round1_data_sha": bool(sc_pin_ok)},
        "sign_selftest": st,
        "gate_ok": bool(not bad and not missing and not bad41 and sc_ok and sc_pin_ok
                        and st["pass_positive"] and st["pass_negated"]),
    }
    print("[GATE] v4.2 entries=%d bad=%d missing=%d | round1 entries=%d bad=%d | "
          "slice_check=%s pin=%s | sign=%s/%s -> %s"
          % (rec["data_sha_v4_2"]["entries"], len(bad), len(missing),
             rec["data_sha_round1"]["entries"], len(bad41), sc_ok, sc_pin_ok,
             st["pass_positive"], st["pass_negated"], "PASS" if rec["gate_ok"] else "FAIL"))
    return rec


# ---------------------------------------------------------------- 数据
def build(train=True):
    if train:
        obs, cmd, a = [], [], []
        for s in TRAIN_SEEDS:
            z = load_npz(E2 / ("seed_%d" % s) / "long_steps.npz")
            sel = np.isin(z["metadata"][:, 0], TRAIN_CONFIGS)
            o, c, t = slices(z)
            obs.append(o[sel]); cmd.append(c[sel]); a.append(t[sel])
    else:
        z = load_npz(E2 / ("seed_%d" % VAL_SEED) / "long_steps.npz")
        sel = np.isin(z["metadata"][:, 0], VAL_CONFIGS)
        o, c, t = slices(z)
        obs, cmd, a = [o[sel]], [c[sel]], [t[sel]]
    return np.concatenate(obs), np.concatenate(cmd), np.concatenate(a)


def main() -> int:
    RUN.mkdir(parents=True, exist_ok=True)
    t_start = time.perf_counter()

    g = gate()
    if not g["gate_ok"]:
        print("ABORT: 闸门未通过，拒绝训练")
        return 1

    Xo, Cm, A = build(True)
    W = len(Xo)
    xmu, xsd = Xo.mean(0), Xo.std(0).clip(1e-2)
    cmu, csd = Cm.reshape(-1, 6).mean(0), Cm.reshape(-1, 6).std(0).clip(1e-6)
    ymu, ysd = A.reshape(-1, 12).mean(0), A.reshape(-1, 12).std(0).clip(1e-6)
    cond_tr = np.concatenate([(Xo - xmu) / xsd, ((Cm - cmu) / csd).reshape(W, -1)],
                             axis=1).astype(np.float32)
    a_tr = ((A - ymu) / ysd).reshape(W, N_OUT).astype(np.float32)
    Vo, Vc, Va = build(False)
    cond_val = np.concatenate([(Vo - xmu) / xsd, ((Vc - cmu) / csd).reshape(len(Vo), -1)],
                              axis=1).astype(np.float32)
    print("[DATA] train %d 窗 (1106+1107 c0-39) | val %d 窗 (1108 c0-39)" % (W, len(Vo)))

    def train_to(epochs: int, snapshots=()):
        """从同一初始化训到 epochs；可选在 snapshots 处保存权重复本。"""
        torch.manual_seed(0)
        net = TCondPriorNet(H)
        opt = torch.optim.Adam(net.parameters(), lr=LR)
        T = torch.from_numpy(cond_tr)
        Y = torch.from_numpy(a_tr)
        rng = np.random.RandomState(0)
        snaps = {}
        for ep in range(epochs):
            net.train()
            sig = rng.uniform(SIGMA_LO, SIGMA_HI, size=W).astype(np.float32)
            eps = rng.randn(W, N_OUT).astype(np.float32)
            z = torch.from_numpy(sig[:, None] * eps)
            vt = torch.from_numpy((a_tr - sig[:, None] * eps) / sig[:, None])  # (a-z)/sigma
            w = torch.from_numpy((sig ** 2).astype(np.float32))                # w(sigma)=sigma^2
            tvec = torch.from_numpy(sig)
            perm = torch.randperm(W)
            for i in range(0, W, BATCH):
                b = perm[i:i + BATCH]
                e = net(T[b], z[b], tvec[b]) - vt[b]
                # 归一化加权：sum(w*e^2)/sum(w)
                loss = (w[b] * (e ** 2).sum(dim=1)).sum() / w[b].sum()
                opt.zero_grad(); loss.backward(); opt.step()
            if (ep + 1) in snapshots:
                snaps[ep + 1] = {k: v.detach().cpu().numpy().copy() for k, v in net.state_dict().items()}
            if (ep + 1) % 400 == 0:
                print("  [ep %4d] loss=%.6e" % (ep + 1, float(loss.detach())), flush=True)
        net.eval()
        return net, snaps

    def state_of(net):
        return {k: v.detach().cpu().numpy().copy() for k, v in net.state_dict().items()}

    def state_hash(sd):
        h = hashlib.sha256()
        for k in sorted(sd):
            h.update(k.encode()); h.update(np.ascontiguousarray(sd[k]).tobytes())
        return h.hexdigest()

    def v_theta(net, cond, z, t):
        with torch.no_grad():
            return net(torch.from_numpy(cond), torch.from_numpy(z),
                       torch.full((len(cond),), float(t), dtype=torch.float32)).numpy()

    def one_step(net, cond, prior_std, eps):
        z = ((0.5 * prior_std + SIG_R * eps).astype(np.float32) if prior_std is not None
             else (SIG_R * eps).astype(np.float32))
        return (z + SIG_R * v_theta(net, cond, z, SIG_R)).reshape(-1, N, 12) * ysd + ymu

    def k_step(net, cond, eps, K):
        x = (SIG_R * eps).astype(np.float32)
        for k in range(K):
            x = x + (SIG_R / K) * v_theta(net, cond, x, SIG_R * (1.0 - k / K))
        return x.reshape(-1, N, 12) * ysd + ymu

    # ---------------------------------------------------------------- 网格训练
    grid = {}
    trained = {}
    snaps_long = {}
    for E in EPOCH_GRID:
        t0 = time.perf_counter()
        net, snaps = train_to(E, snapshots=(400, 800, 1600) if E == max(EPOCH_GRID) else ())
        if E == max(EPOCH_GRID):
            snaps_long = snaps
        wall = time.perf_counter() - t0
        sd = state_of(net)
        h_state = state_hash(sd)
        np.savez(RUN / ("weights_ep%d.npz" % E),
                 **{"w_" + k.replace(".", "_"): v for k, v in sd.items()},
                 xmu=xmu, xsd=xsd, cmu=cmu, csd=csd, ymu=ymu, ysd=ysd,
                 n_params=np.array([int(sum(v.size for v in sd.values()))]),
                 state_sha256=np.array([h_state]), epochs=np.array([E]))
        # val ΔR²(A2, ε seed=0)
        eps_v = np.random.RandomState(0).randn(len(Vo), N_OUT).astype(np.float32)
        pv = one_step(net, cond_val, None, eps_v)
        np.savez(RUN / ("val_preds_ep%d.npz" % E), pred=pv, truth=Va, configs=VAL_CONFIGS)
        r2v = float(delta_r2(pv, Va))
        grid[int(E)] = {"val_r2_A2": r2v, "train_wall_s": float(wall),
                        "weights_sha256": sha256(RUN / ("weights_ep%d.npz" % E)),
                        "state_sha256": h_state}
        trained[int(E)] = net
        print("[GRID] epochs=%-4d val ΔR²(A2)=%.6f  wall=%.2f s" % (E, r2v, wall), flush=True)

    # nesting 检查：3200 轮内快照 vs 三个独立训练的最终权重
    # 若四次训练是同一初始化 + 同一 RNG 流，则 3200 轮在 ep400 处的权重应与 ep400 独立轮逐位相同
    nesting = {}
    for e in (400, 800, 1600):
        if e in snaps_long and e in grid:
            h_snap = state_hash(snaps_long[e])
            nesting[str(e)] = {"snapshot_in_3200run": h_snap,
                               "standalone_train": grid[e]["state_sha256"],
                               "bit_equal": bool(h_snap == grid[e]["state_sha256"])}
    nesting["all_bit_equal"] = bool(all(v["bit_equal"] for k, v in nesting.items() if k.isdigit()))
    print("[NESTING] " + "  ".join("%s:%s" % (k, v["bit_equal"])
                                   for k, v in nesting.items() if k.isdigit())
          + "  -> all=%s" % nesting["all_bit_equal"], flush=True)

    best_epoch = max(grid, key=lambda k: grid[k]["val_r2_A2"])
    sel = trained[best_epoch]
    print("[SELECT] best epoch = %d (val ΔR²(A2)=%.6f)" % (best_epoch, grid[best_epoch]["val_r2_A2"]))

    # ---------------------------------------------------------------- A1 先验算子
    from w7_oswam_2p1 import fit_corrected_prior, causal_prior_vec  # noqa: E402
    assets = fit_corrected_prior(list(TRAIN_SEEDS), TRAIN_CONFIGS)

    def cond_of(obs, cmd):
        return np.concatenate([(obs - xmu) / xsd, ((cmd - cmu) / csd).reshape(len(obs), -1)],
                              axis=1).astype(np.float32)

    # ---------------------------------------------------------------- 留出（只碰一次）
    preds = {k: [] for k in ("A1", "A2", "A3_K5", "A3_K10")}
    truths, seeds_l = [], []
    for sd_ in HELDOUT_SEEDS:
        z = load_npz(HO / ("seed_%d" % sd_) / "long_steps.npz")
        sch = json.loads((HO / ("seed_%d" % sd_) / "schema.json").read_text(encoding="utf-8"))
        obs, cmd, a_true = slices(z)
        cond = cond_of(obs, cmd)
        ctx = np.stack([np.array([1.0, *sch["conditions"][int(m)]["target"][:5],
                                  sch["conditions"][int(m)]["height"]]) for m in z["metadata"][:, 0]])
        ud = z["applied_target"][:, 0:N] - z["factual_applied_target"][:, 0:N]
        prior = np.stack([causal_prior_vec(assets, ctx[i], ud[i]) for i in range(len(obs))])
        prior_std = ((prior - ymu) / ysd).reshape(len(obs), -1).astype(np.float32)
        eps = np.random.RandomState(0).randn(len(obs), N_OUT).astype(np.float32)
        preds["A1"].append(one_step(sel, cond, prior_std, eps))
        preds["A2"].append(one_step(sel, cond, None, eps))
        preds["A3_K5"].append(k_step(sel, cond, eps, 5))
        preds["A3_K10"].append(k_step(sel, cond, eps, 10))
        truths.append(a_true); seeds_l.append(sd_)

    detail, r2s = {}, {}
    T_all = np.stack(truths)
    for k in preds:
        P = np.stack(preds[k])
        np.savez(RUN / ("preds_%s.npz" % k), pred=P, truth=T_all, seeds=np.array(seeds_l),
                 selected_epoch=np.array([best_epoch]))
        r2s[k] = [float(delta_r2(P[i], T_all[i])) for i in range(len(seeds_l))]
        res = (P - T_all).reshape(-1)
        detail[k] = {"r2_per_seed": r2s[k], "r2_mean": float(np.mean(r2s[k])),
                     "rmse_pooled": float(np.sqrt(np.mean(res ** 2))),
                     "abs_max": float(np.max(np.abs(res))),
                     "per_dim_rmse": np.sqrt(np.mean((P - T_all) ** 2, axis=(0, 1))).tolist()}

    # ε 稳健行（选型后只报告，不再选权重）
    robust = {k: [detail[k]["r2_mean"]] for k in preds}
    for es in EPS_SEEDS[1:]:
        acc = {k: [] for k in preds}
        for sd_ in HELDOUT_SEEDS:
            z = load_npz(HO / ("seed_%d" % sd_) / "long_steps.npz")
            sch = json.loads((HO / ("seed_%d" % sd_) / "schema.json").read_text(encoding="utf-8"))
            obs, cmd, a_true = slices(z)
            cond = cond_of(obs, cmd)
            ctx = np.stack([np.array([1.0, *sch["conditions"][int(m)]["target"][:5],
                                      sch["conditions"][int(m)]["height"]]) for m in z["metadata"][:, 0]])
            ud = z["applied_target"][:, 0:N] - z["factual_applied_target"][:, 0:N]
            prior = np.stack([causal_prior_vec(assets, ctx[i], ud[i]) for i in range(len(obs))])
            pstd = ((prior - ymu) / ysd).reshape(len(obs), -1).astype(np.float32)
            eps = np.random.RandomState(es).randn(len(obs), N_OUT).astype(np.float32)
            acc["A1"].append(delta_r2(one_step(sel, cond, pstd, eps), a_true))
            acc["A2"].append(delta_r2(one_step(sel, cond, None, eps), a_true))
            acc["A3_K5"].append(delta_r2(k_step(sel, cond, eps, 5), a_true))
            acc["A3_K10"].append(delta_r2(k_step(sel, cond, eps, 10), a_true))
        for k in preds:
            robust[k].append(float(np.mean(acc[k])))
    robust_stat = {k: {"values": v, "mean5": float(np.mean(v)),
                       "spread_max_min": float(np.max(v) - np.min(v))} for k, v in robust.items()}

    # 延迟（seed_3906，per-window）
    z0 = load_npz(HO / "seed_3906" / "long_steps.npz")
    sch0 = json.loads((HO / "seed_3906" / "schema.json").read_text(encoding="utf-8"))
    obs0, cmd0, _ = slices(z0)
    cond0 = cond_of(obs0, cmd0)
    ctx0 = np.stack([np.array([1.0, *sch0["conditions"][int(m)]["target"][:5],
                               sch0["conditions"][int(m)]["height"]]) for m in z0["metadata"][:, 0]])
    ud0 = z0["applied_target"][:, 0:N] - z0["factual_applied_target"][:, 0:N]
    pr0 = np.stack([causal_prior_vec(assets, ctx0[i], ud0[i]) for i in range(len(obs0))])
    pr0s = ((pr0 - ymu) / ysd).reshape(len(obs0), -1).astype(np.float32)
    eps0 = np.random.RandomState(0).randn(len(obs0), N_OUT).astype(np.float32)
    lat = {}
    for name in ("A1", "A2", "A3_K5", "A3_K10"):
        ts = []
        for i in range(len(obs0)):
            t0 = time.perf_counter()
            c1, e1 = cond0[i:i + 1], eps0[i:i + 1]
            if name == "A1":
                one_step(sel, c1, pr0s[i:i + 1], e1)
            elif name == "A2":
                one_step(sel, c1, None, e1)
            elif name == "A3_K5":
                k_step(sel, c1, e1, 5)
            else:
                k_step(sel, c1, e1, 10)
            ts.append((time.perf_counter() - t0) * 1000.0)
        lat[name] = {"p50_ms": float(np.percentile(ts, 50)), "p95_ms": float(np.percentile(ts, 95))}

    a2 = detail["A2"]["r2_mean"]
    gate1 = bool(a2 >= detail["A3_K5"]["r2_mean"] - TOL_MAIN and a2 >= detail["A3_K10"]["r2_mean"] - TOL_MAIN)
    gate1_sec = bool(a2 >= detail["A3_K5"]["r2_mean"] - TOL_SECONDARY
                     and a2 >= detail["A3_K10"]["r2_mean"] - TOL_SECONDARY)
    g2 = float(detail["A1"]["r2_mean"] - a2)
    total = time.perf_counter() - t_start

    report = {
        "task": "OSWAM round2 (v4.2): normalized sigma^2-weighted loss, fixed epoch grid, val-selected weights",
        "prereg": {"path": "results/oswam_round1/PREREG_v4_2.md",
                   "sha256": sha256(OUT / "PREREG_v4_2.md"),
                   "bytes": (OUT / "PREREG_v4_2.md").stat().st_size},
        "gate": g,
        "recipe": {"loss": "L = sum_i w(sigma_i)*||v_theta - (a-z)/sigma||^2 / sum_i w(sigma_i)",
                   "w": "sigma^2", "normalized": True,
                   "note_loss_scale": "≈0.1425x round1 mean(e^2)（小约 7 倍）；记录、不补偿；loss 不跨轮横比",
                   "epoch_grid": list(EPOCH_GRID), "selection": "val 1108 c0-39 (480 windows), ΔR²(A2), eps seed=0",
                   "heldout_touched_once": True,
                   "unchanged_vs_round1": "Adam 1e-3 / batch 256 / sigma~U(0.05,1.0] RandomState(0) / "
                                          "TCondPriorNet 4416 / 数据与标准化 / 三臂与判据"},
        "model": {"name": "TCondPriorNet", "h": H,
                  "params": int(sum(v.size for v in state_of(trained[max(EPOCH_GRID)]).values()))},
        "grid": {str(k): v for k, v in grid.items()},
        "nesting_check": nesting,
        "selected_epoch": int(best_epoch),
        "arms": detail,
        "gates": {
            "G1_main": {"rule": "ΔR²(A2) >= ΔR²(A3_K5)−0.02 且 >= ΔR²(A3_K10)−0.02",
                        "A2": a2, "A3_K5": detail["A3_K5"]["r2_mean"],
                        "A3_K10": detail["A3_K10"]["r2_mean"], "pass": gate1},
            "G1_secondary_0p01": {"pass": gate1_sec},
            "G1_sensitivity_max_A1_A2": {"max": max(detail["A1"]["r2_mean"], a2),
                                         "pass": bool(max(detail["A1"]["r2_mean"], a2)
                                                      >= detail["A3_K5"]["r2_mean"] - TOL_MAIN
                                                      and max(detail["A1"]["r2_mean"], a2)
                                                      >= detail["A3_K10"]["r2_mean"] - TOL_MAIN)},
            "G2_prior_gap": {"value": g2, "needs_replication": bool(g2 > 0.05)},
            "G3_latency": {"p95_ms": {k: v["p95_ms"] for k, v in lat.items()},
                           "ratio_K5_over_1step": float(lat["A3_K5"]["p95_ms"] / max(lat["A2"]["p95_ms"], 1e-9))},
        },
        "robustness_eps_5runs": robust_stat,
        "verdict": {"G1_pass": gate1,
                    "conclusion": ("同一 t/σ 条件化 v_θ（v4.2 配方）下，一步不劣于同场 K 步（K=5,10）"
                                   if gate1 else
                                   "v4.2 配方下形式命题仍未成立：一步劣于 K 步超过 0.02（负结果照记，不换口径）")},
        "compute": {"trainings": len(EPOCH_GRID), "total_wall_s": float(total),
                    "limits": {"trainings_max": 6, "per_training_min": 2, "total_hours": 1}},
        "script": {"path": str(Path(__file__).resolve()), "bytes": Path(__file__).stat().st_size,
                   "sha256": sha256(Path(__file__).resolve())},
        "round1_untouched": {"result.json": sha256(OUT / "result.json"),
                             "PREREG.md": sha256(OUT / "PREREG.md"),
                             "data_sha.json": sha256(OUT / "data_sha.json"),
                             "slice_check.json": sha256(OUT / "slice_check.json")},
    }
    p = OUT / "result_round2.json"
    p.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    lines = ["round2（v4.2，并列第二轮）", "selected_epoch=%d" % best_epoch]
    lines += ['%s %d B %s' % (f.name, f.stat().st_size, sha256(f))
              for f in sorted(RUN.glob('*')) if f.is_file() and f.name != 'RUN_SHA.txt']
    (RUN / "RUN_SHA.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")

    print()
    print("[VAL GRID] " + "  ".join("%d:%.6f" % (k, v["val_r2_A2"]) for k, v in sorted(grid.items())))
    print("[HELDOUT]  " + "  ".join("%s=%.6f" % (k, v["r2_mean"]) for k, v in detail.items()))
    print("[G1] pass=%s | [G2] %.4f | [G3] p95 K5/1step=%.2f"
          % (gate1, g2, lat["A3_K5"]["p95_ms"] / max(lat["A2"]["p95_ms"], 1e-9)))
    print("[OUT] result_round2.json %d B sha256=%s" % (p.stat().st_size, sha256(p)))
    print("[DONE] total wall = %.1f s" % total)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
