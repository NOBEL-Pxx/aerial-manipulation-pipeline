# -*- coding: utf-8 -*-
"""oswam_round6_capacity.py -- round6 容量扫描（复现闸 → h×seeds → 扩数据 → 判定）

依据：results/oswam_round6/PREREG_round6.md（17,967 B / FAF3630F…）
约束（写死，不在代码里改）：
  · 特征/标签/划分/评分与 round2 逐字相同：cond = 28 obs + 48 cmd，input = [cond, z, t] = 173 维，
    目标 (a − σ·ε)/σ，σ_r ~ U(0.05, 1.0]（RandomState(0)），Adam 1e-3 / batch 256；
  · 只改宽度 h 与训练 configs 数（1× = 0–39 共 960 窗；1.25× = 0–49 共 1,200 窗）；
  · 复现闸：h=16 / seed=0 / 1× / 3,200 ep 的四臂读数须与已签 round2 各差 ≤1e-6，否则 ABORT；
  · 每配置 3 个 seed（0/1/2），报 mean±sd；
  · 测试集指纹起止各算一次，不符即 ABORT（指纹定义见 fingerprint() 与 pins 文件）。

用法（顺序执行）：
  python -X utf8 oswam_round6_capacity.py repro
  python -X utf8 oswam_round6_capacity.py sweep
  python -X utf8 oswam_round6_capacity.py expand
  python -X utf8 oswam_round6_capacity.py report
"""
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
sys.path.insert(0, r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core")

import oswam_round1_train as T                                   # noqa: E402
from w7_oswam_2p1 import fit_corrected_prior, causal_prior_vec    # noqa: E402

R6 = BASE / "results" / "oswam_round6"
RUNS = R6 / "runs"
E2 = Path(T.E2)
HO = Path(T.HO)
PINS = R6 / "fingerprint_pins.json"

EPOCHS = 3200
SEEDS_SWEEP = (0, 1, 2)
WIDTHS = (16, 64, 128)
CFG_1X = list(range(40))          # 960 窗
CFG_125X = list(range(50))        # 1,200 窗
ROUND2_A2 = 0.7562885483105978    # 已签 round2（result_round2.json）
ROUND2_ARMS = {"A1": 0.6739779810110728, "A2": ROUND2_A2,
               "A3_K5": 0.37595941484242305, "A3_K10": 0.2989655420803878}
TOL = 1e-6


def _sha(p: Path) -> str:
    h = hashlib.sha256()
    h.update(p.read_bytes())
    return h.hexdigest()


def fingerprint(seeds, root: Path) -> str:
    """指纹定义：按 seed 升序取 <root>/seed_X/long_steps.npz 的 sha256 十六进制串，
    换行连接后再 sha256。**文档化定义**，起止各算一次用于证「测试集未动」。"""
    h = hashlib.sha256()
    for s in seeds:
        h.update((_sha(root / ("seed_%d" % s) / "long_steps.npz") + "\n").encode())
    return h.hexdigest()


def _pins():
    if PINS.exists():
        return json.loads(PINS.read_text(encoding="utf-8"))
    return {}


def build_data(configs):
    tr_obs, tr_cmd, tr_a = [], [], []
    for s in T.TRAIN_SEEDS:
        z = T.load_npz(E2 / ("seed_%d" % s) / "long_steps.npz")
        sel = np.isin(z["metadata"][:, 0], configs)
        o, c, a = T.slices(z)
        tr_obs.append(o[sel]); tr_cmd.append(c[sel]); tr_a.append(a[sel])
    X = np.concatenate(tr_obs); Cmd = np.concatenate(tr_cmd); A = np.concatenate(tr_a)
    W = len(X)
    xmu, xsd = X.mean(0), X.std(0).clip(1e-2)
    cmu, csd = Cmd.reshape(-1, 6).mean(0), Cmd.reshape(-1, 6).std(0).clip(1e-6)
    ymu, ysd = A.reshape(-1, 12).mean(0), A.reshape(-1, 12).std(0).clip(1e-6)
    cond = np.concatenate([(X - xmu) / xsd, ((Cmd - cmu) / csd).reshape(W, -1)], axis=1).astype(np.float32)
    atrg = ((A - ymu) / ysd).reshape(W, T.N_OUT).astype(np.float32)
    norm = dict(xmu=xmu, xsd=xsd, cmu=cmu, csd=csd, ymu=ymu, ysd=ysd)
    return cond, atrg, norm, W


def train(h, seed, epochs, configs):
    torch.manual_seed(seed)          # round2 用 0（oswam_round1_train.py L157）
    cond, a_tr, norm, W = build_data(configs)
    net = T.TCondPriorNet(h)
    params = int(sum(p.numel() for p in net.parameters()))
    opt = torch.optim.Adam(net.parameters(), lr=T.LR)
    Tcond = torch.from_numpy(cond); Atgt = torch.from_numpy(a_tr)
    rng = np.random.RandomState(0)   # 与 round2 一致：σ/ε 采样器 seed=0
    t0 = time.perf_counter()
    loss = None
    for ep in range(epochs):
        net.train()
        sig = rng.uniform(T.SIGMA_LO, T.SIGMA_HI, size=W).astype(np.float32)
        eps = rng.randn(W, T.N_OUT).astype(np.float32)
        z0 = torch.from_numpy(sig[:, None] * eps)
        vt = torch.from_numpy((a_tr - sig[:, None] * eps) / sig[:, None])
        w = torch.from_numpy((sig ** 2).astype(np.float32))     # w(σ)=σ²（round2 v4.2 写死）
        tvec = torch.from_numpy(sig)
        perm = torch.randperm(W)
        for i in range(0, W, T.BATCH):
            b = perm[i:i + T.BATCH]
            e = net(Tcond[b], z0[b], tvec[b]) - vt[b]
            # 归一化 σ² 加权：sum(w·e²)/sum(w)（逐字取 oswam_round2_train.py L178–179）
            loss = (w[b] * (e ** 2).sum(dim=1)).sum() / w[b].sum()
            opt.zero_grad(); loss.backward(); opt.step()
    wall = time.perf_counter() - t0
    net.eval()
    return net, norm, dict(h=h, seed=seed, epochs=epochs, n_train_windows=W,
                           n_configs=len(configs), params=params, train_wall_s=wall,
                           final_loss=None if loss is None else float(loss.detach()))


def evaluate(net, norm, configs):
    """与 round2 逐字相同的留出评估（6 seed，eps seed=0，四臂）。"""
    xmu, xsd = norm["xmu"], norm["xsd"]
    cmu, csd, ymu, ysd = norm["cmu"], norm["csd"], norm["ymu"], norm["ysd"]
    assets = fit_corrected_prior(list(T.TRAIN_SEEDS), configs)
    per = {k: [] for k in ("A1", "A2", "A3_K5", "A3_K10")}

    def cond_of(obs, cmd):
        return np.concatenate([(obs - xmu) / xsd, ((cmd - cmu) / csd).reshape(len(obs), -1)],
                              axis=1).astype(np.float32)

    def v_theta(c, z, t):
        with torch.no_grad():
            return net(torch.from_numpy(c), torch.from_numpy(z),
                       torch.full((len(c),), float(t), dtype=torch.float32)).numpy()

    def one_step(c, prior_std, eps):
        z = (0.5 * prior_std + T.SIG_R * eps).astype(np.float32) if prior_std is not None \
            else (T.SIG_R * eps).astype(np.float32)
        return (z + T.SIG_R * v_theta(c, z, T.SIG_R)).reshape(-1, T.N, 12) * ysd + ymu

    def k_step(c, eps, K):
        x = (T.SIG_R * eps).astype(np.float32)
        for k in range(K):
            x = x + (T.SIG_R / K) * v_theta(c, x, T.SIG_R * (1.0 - k / K))
        return x.reshape(-1, T.N, 12) * ysd + ymu

    for sd in T.HELDOUT_SEEDS:
        z = T.load_npz(HO / ("seed_%d" % sd) / "long_steps.npz")
        schema = json.loads((HO / ("seed_%d" % sd) / "schema.json").read_text(encoding="utf-8"))
        obs, cmd, a_true = T.slices(z)
        meta = z["metadata"]
        c = cond_of(obs, cmd)
        ctx = np.stack([np.array([1.0, *schema["conditions"][int(m)]["target"][:5],
                                  schema["conditions"][int(m)]["height"]]) for m in meta[:, 0]])
        ud = z["applied_target"][:, 0:T.N] - z["factual_applied_target"][:, 0:T.N]
        prior = np.stack([causal_prior_vec(assets, ctx[i], ud[i]) for i in range(len(obs))])
        prior_std = ((prior - ymu) / ysd).reshape(len(obs), -1).astype(np.float32)
        eps = np.random.RandomState(0).randn(len(obs), T.N_OUT).astype(np.float32)
        preds = {"A1": one_step(c, prior_std, eps), "A2": one_step(c, None, eps),
                 "A3_K5": k_step(c, eps, 5), "A3_K10": k_step(c, eps, 10)}
        for k, p in preds.items():
            per[k].append(T.delta_r2(p, a_true))
    return {k: {"r2_mean": float(np.mean(v)), "r2_per_seed": [float(x) for x in v]}
            for k, v in per.items()}


def run_one(tag, h, seed, configs):
    RUNS.mkdir(parents=True, exist_ok=True)
    net, norm, meta = train(h, seed, EPOCHS, configs)
    arms = evaluate(net, norm, configs)
    out = {"tag": tag, "model": meta, "arms": arms,
           "round2_ref": ROUND2_ARMS,
           "delta_A2_vs_round2": arms["A2"]["r2_mean"] - ROUND2_A2,
           "fingerprints": {"heldout": fingerprint(T.HELDOUT_SEEDS, HO),
                            "train": fingerprint(T.TRAIN_SEEDS, E2)},
           "wall_s": time.perf_counter()}
    p = RUNS / (tag + ".json")
    p.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[RUN] %-10s h=%-3d seed=%d params=%d A1=%.6f A2=%.6f K5=%.6f K10=%.6f wall=%.1fs"
          % (tag, h, seed, meta["params"], arms["A1"]["r2_mean"], arms["A2"]["r2_mean"],
             arms["A3_K5"]["r2_mean"], arms["A3_K10"]["r2_mean"], meta["train_wall_s"]), flush=True)
    return out


def _check_fp():
    pins = _pins()
    ho = fingerprint(T.HELDOUT_SEEDS, HO)
    tr = fingerprint(T.TRAIN_SEEDS, E2)
    ok = True
    for k, v in (("heldout", ho), ("train", tr)):
        if k in pins and pins[k] != v:
            print("[ABORT] 指纹不符 %s: 现算 %s != pinned %s" % (k, v, pins[k])); ok = False
    print("[FP] heldout=%s train=%s pins=%s" % (ho, tr, pins or "(无 pins，仅登记)"))
    return ok


def phase_repro():
    if not _check_fp():
        return 2
    out = run_one("repro_h16_s0", 16, 0, CFG_1X)
    worst, bad = 0.0, {}
    for k, ref in ROUND2_ARMS.items():
        d = abs(out["arms"][k]["r2_mean"] - ref)
        worst = max(worst, d)
        if d > TOL:
            bad[k] = d
    res = {"gate": "C16/s=0/1x/3200ep vs round2", "worst_abs_diff": worst, "tol": TOL,
           "fail": bad, "round2_ref": ROUND2_ARMS,
           "measured": {k: out["arms"][k]["r2_mean"] for k in ROUND2_ARMS},
           "params": out["model"]["params"], "pass": not bad}
    (R6 / "repro.json").write_text(json.dumps(res, ensure_ascii=False, indent=2) + "\n",
                                   encoding="utf-8")
    print("[REPRO] worst_abs_diff=%.3e tol=%.0e -> %s"
          % (worst, TOL, "PASS" if not bad else "ABORT" + str(bad)))
    return 0 if not bad else 3


def phase_sweep():
    for h in WIDTHS:
        for s in SEEDS_SWEEP:
            run_one("h%d_s%d" % (h, s), h, s, CFG_1X)
    return 0


def phase_expand():
    idx = [json.loads(p.read_text(encoding="utf-8")) for p in sorted(RUNS.glob("h*_s*.json"))]
    best = max(idx, key=lambda d: d["arms"]["A2"]["r2_mean"])["model"]["h"]
    print("[EXPAND] 最优宽度 h=%d（按 1× sweep 的 A2 mean）" % best)
    for s in SEEDS_SWEEP:
        run_one("h%d_s%d_125x" % (best, s), best, s, CFG_125X)
    return 0


def phase_report():
    runs = {}
    for p in sorted(RUNS.glob("*.json")):
        d = json.loads(p.read_text(encoding="utf-8"))
        runs[d["tag"]] = d
    def agg(tags):
        if not tags:
            return None
        a2 = [runs[t]["arms"]["A2"]["r2_mean"] for t in tags]
        return {"tags": list(tags), "A2_mean": float(np.mean(a2)),
                "A2_sd": float(np.std(a2, ddof=1)) if len(a2) > 1 else None,
                "A2_values": a2,
                "A1_mean": float(np.mean([runs[t]["arms"]["A1"]["r2_mean"] for t in tags])),
                "K5_mean": float(np.mean([runs[t]["arms"]["A3_K5"]["r2_mean"] for t in tags])),
                "K10_mean": float(np.mean([runs[t]["arms"]["A3_K10"]["r2_mean"] for t in tags])),
                "params": runs[tags[0]]["model"]["params"],
                "wall_s": float(np.sum([runs[t]["model"]["train_wall_s"] for t in tags]))}
    grp = {}
    for h in WIDTHS:
        tags = ["h%d_s%d" % (h, s) for s in SEEDS_SWEEP if ("h%d_s%d" % (h, s)) in runs]
        if tags:
            grp["h%d" % h] = agg(tags)
    exp = [t for t in runs if t.endswith("_125x")]
    if exp:
        grp["expand_125x"] = agg(sorted(exp))
    bestk = max((k for k in grp if k != "expand_125x"),
                key=lambda k: grp[k]["A2_mean"], default=None)
    sd_best = grp[bestk]["A2_sd"] if bestk else None
    d_a2 = grp[bestk]["A2_mean"] - ROUND2_A2 if bestk else None
    precond = None
    if bestk:
        precond = bool(grp[bestk]["A2_mean"] > max(grp[bestk]["K5_mean"], grp[bestk]["K10_mean"]))
    if bestk is None:
        branch, text = "未见结果", "runs/ 为空"
    elif not precond:
        branch, text = "判据失效", "A2 未高于 K5/K10，前置条件不成立"
    elif d_a2 >= 0.10 and grp[bestk]["A2_mean"] >= 0.90 and sd_best and d_a2 > 2 * sd_best:
        branch = "A 容量确认为瓶颈"
        text = "A2=%.4f（Δ=%.4f > 2sd=%.4f）" % (grp[bestk]["A2_mean"], d_a2, 2 * sd_best)
    elif 0.02 <= d_a2 < 0.10 and sd_best and d_a2 > 2 * sd_best:
        branch = "B 容量是次要因素"
        text = "A2=%.4f（Δ=%.4f）" % (grp[bestk]["A2_mean"], d_a2)
    elif d_a2 < 0.02:
        branch = "C 容量不是瓶颈"
        text = "Δ=%.4f < 0.02" % d_a2
    else:
        branch = "C 容量不是瓶颈（不可分辨）"
        text = "Δ=%.4f 未超 2sd=%.4f -> 不可分辨" % (d_a2, 2 * sd_best or 0.0)
    doc = {"task": "OSWAM round6 容量扫描（PREREG_round6）",
           "prereg": {"path": "results/oswam_round6/PREREG_round6.md",
                      "sha256": _sha(R6 / "PREREG_round6.md")},
           "round2_baseline": {"A2": ROUND2_A2, "arms": ROUND2_ARMS,
                               "source": "results/oswam_round1/result_round2.json",
                               "sha256": _sha(BASE / "results/oswam_round1/result_round2.json")},
           "epochs": EPOCHS, "seeds": list(SEEDS_SWEEP), "widths": list(WIDTHS),
           "grid": grp, "best_width": bestk, "delta_A2": d_a2, "sd_best": sd_best,
           "precondition_A2_gt_K": precond, "verdict": {"branch": branch, "text": text},
           "fingerprints": {"heldout": fingerprint(T.HELDOUT_SEEDS, HO),
                            "train": fingerprint(T.TRAIN_SEEDS, E2)},
           "no_post_hoc_subset": "任何子集统计只作登记性事实、不作判据",
           "honesty": "只对本任务与 seed 集成立；不写一步可行/不可行或 OSWAM 无用"}
    p = R6 / "result_round6.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: {"A2_mean": round(v["A2_mean"], 6), "sd": (None if v["A2_sd"] is None else round(v["A2_sd"], 6)),
                          "params": v["params"]} for k, v in grp.items()}, ensure_ascii=False))
    print("[VERDICT] %s | %s" % (branch, text))
    print("[OUT] result_round6.json %d B %s" % (p.stat().st_size, _sha(p)[:16]))
    return 0


def main() -> int:
    phase = sys.argv[1] if len(sys.argv) > 1 else ""
    table = {"repro": phase_repro, "sweep": phase_sweep, "expand": phase_expand,
             "report": phase_report}
    if phase not in table:
        print(__doc__); return 2
    return table[phase]()


if __name__ == "__main__":
    raise SystemExit(main())
