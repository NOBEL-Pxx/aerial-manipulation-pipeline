# -*- coding: utf-8 -*-
"""oswam_round3_arrays.py -- round3 数组块（PREREG_round3 v6 §5）

零训练：用 round2 选中权重 weights_ep3200.npz（B7B77754…）重跑 3906–3911 开环推理，
把 ε 稳健行与 G3 延迟的**原始数组**落盘，使 Judger 能从数组直接复算。

落盘（results/oswam_round3/arrays/）：
  truth_heldout.npz                      truth float32 (6,600,8,12) + seeds int64 (6,) + note
  preds_{arm}_eps{0..4}.npz  (20 个)      pred float32 (6,600,8,12), eps_seed, arm, weights_sha256, truth_sha256
  eps_meta.json                          ε/标准化/还原/ΔR² 公式
  latency/lat_{arm}.npz (4 个)            t_ms float64 (600,) + 口径元数据

对账目标（round2 result_round2.json）：
  ε spread  A1 0.01011 / A2 0.00807 / A3_K5 0.018436 / A3_K10 0.019789
  G3 p95    A1 0.1052 / A2 0.1121 / A3_K5 0.2237 / A3_K10 0.3491 ms
  ε 需逐位对账；G3 只比量级与 K5/一步比值方向（PREREG v6 措辞）。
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
R1 = BASE / "results" / "oswam_round1"
R3 = BASE / "results" / "oswam_round3"
ARR = R3 / "arrays"
LAT = ARR / "latency"
HO = BASE / "results" / "w7_heldout"
W_FILE = R1 / "runs/round2/weights_ep3200.npz"
sys.path.insert(0, str(BASE))
sys.path.insert(0, CORE)

from oswam_round1_train import TCondPriorNet, slices, delta_r2, load_npz, N, BODY  # noqa: E402

HELDOUT = (3906, 3907, 3908, 3909, 3910, 3911)
EPS_SEEDS = (0, 1, 2, 3, 4)
ARMS = ("A1", "A2", "A3_K5", "A3_K10")
N_OUT = N * 12
SIG_R = 0.5
ROUND2_REF = {
    "eps_spread": {"A1": 0.010109, "A2": 0.008071, "A3_K5": 0.018436, "A3_K10": 0.019789},
    "g3_p95": {"A1": 0.1052, "A2": 0.1121, "A3_K5": 0.2237, "A3_K10": 0.3491},
}


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def load_model():
    z = np.load(W_FILE)
    sk = [k for k in z.files if k.startswith("w_")]
    sd = {}
    for k in sk:
        sd[k[2:].replace("_", ".")] = torch.from_numpy(z[k])
    net = TCondPriorNet(16)
    net.load_state_dict(sd)
    net.eval()
    return net, z


def main() -> int:
    ARR.mkdir(parents=True, exist_ok=True)
    LAT.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    t0 = time.perf_counter()

    net, wz = load_model()
    xmu, xsd = wz["xmu"], wz["xsd"]
    cmu, csd = wz["cmu"], wz["csd"]
    ymu, ysd = wz["ymu"], wz["ysd"]
    w_sha = sha256(W_FILE)
    print("[MODEL] params=%d  weights_sha256=%s" % (sum(p.numel() for p in net.parameters()), w_sha[:16]))

    from w7_oswam_2p1 import fit_corrected_prior, causal_prior_vec  # noqa: E402
    assets = fit_corrected_prior([1106, 1107], list(range(40)))

    def cond_of(obs, cmd):
        return np.concatenate([(obs - xmu) / xsd,
                               ((cmd - cmu) / csd).reshape(len(obs), -1)], axis=1).astype(np.float32)

    def v_theta(cond, z, t):
        with torch.no_grad():
            return net(torch.from_numpy(cond), torch.from_numpy(z),
                       torch.full((len(cond),), float(t), dtype=torch.float32)).numpy()

    def one_step(cond, prior_std, eps):
        z = ((0.5 * prior_std + SIG_R * eps).astype(np.float32) if prior_std is not None
             else (SIG_R * eps).astype(np.float32))
        return (z + SIG_R * v_theta(cond, z, SIG_R)).reshape(-1, N, 12) * ysd + ymu

    def k_step(cond, eps, K):
        x = (SIG_R * eps).astype(np.float32)
        for k in range(K):
            x = x + (SIG_R / K) * v_theta(cond, x, SIG_R * (1.0 - k / K))
        return x.reshape(-1, N, 12) * ysd + ymu

    # ---------------- 载入留出并预算 cond / 先验 ----------------
    data = []
    for s in HELDOUT:
        z = load_npz(HO / ("seed_%d" % s) / "long_steps.npz")
        sch = json.loads((HO / ("seed_%d" % s) / "schema.json").read_text(encoding="utf-8"))
        obs, cmd, a_true = slices(z)
        cond = cond_of(obs, cmd)
        ctx = np.stack([np.array([1.0, *sch["conditions"][int(m)]["target"][:5],
                                  sch["conditions"][int(m)]["height"]]) for m in z["metadata"][:, 0]])
        ud = z["applied_target"][:, 0:N] - z["factual_applied_target"][:, 0:N]
        prior = np.stack([causal_prior_vec(assets, ctx[i], ud[i]) for i in range(len(obs))])
        prior_std = ((prior - ymu) / ysd).reshape(len(obs), -1).astype(np.float32)
        data.append({"seed": s, "cond": cond, "prior": prior_std, "truth": a_true, "n": len(obs)})

    truth = np.stack([d["truth"] for d in data]).astype(np.float32)
    tpath = ARR / "truth_heldout.npz"
    np.savez(tpath, truth=truth, seeds=np.array(HELDOUT, dtype=np.int64),
             note=np.array(["a_true = (post-factual)[:8, BODY]; PREREG_round3 §5"]))
    truth_sha = sha256(tpath)
    print("[TRUTH] %s shapes=%s sha=%s" % (tpath.name, truth.shape, truth_sha[:16]))

    # ---------------- 20 个 preds ----------------
    spreads, per_eps = {}, {}
    for arm in ARMS:
        r2s_by_eps = []
        for es in EPS_SEEDS:
            preds = []
            for d in data:
                eps = np.random.RandomState(es).randn(d["n"], N_OUT).astype(np.float32)
                if arm == "A1":
                    preds.append(one_step(d["cond"], d["prior"], eps))
                elif arm == "A2":
                    preds.append(one_step(d["cond"], None, eps))
                elif arm == "A3_K5":
                    preds.append(k_step(d["cond"], eps, 5))
                else:
                    preds.append(k_step(d["cond"], eps, 10))
            P = np.stack(preds).astype(np.float32)
            np.savez(ARR / ("preds_%s_eps%d.npz" % (arm, es)), pred=P, eps_seed=np.int32(es),
                     arm=np.array([arm]), weights_sha256=np.array([w_sha]),
                     truth_sha256=np.array([truth_sha]))
            r2s_by_eps.append([float(delta_r2(P[i], truth[i])) for i in range(len(HELDOUT))])
        means = [float(np.mean(v)) for v in r2s_by_eps]
        per_eps[arm] = means
        spreads[arm] = float(max(means) - min(means))
    print("[EPS] spread " + "  ".join("%s=%.6f(round2 %.6f)" % (a, spreads[a], ROUND2_REF["eps_spread"][a])
                                       for a in ARMS))

    # ---------------- G3 延迟（seed 3906, 600 窗, warmup=10, threads=1） ----------------
    d0 = next(d for d in data if d["seed"] == 3906)
    lat, p95 = {}, {}
    for arm in ARMS:
        ts = []
        for i in range(d0["n"]):
            c1 = d0["cond"][i:i + 1]
            e1 = np.random.RandomState(0).randn(1, N_OUT).astype(np.float32)
            if i < 10:      # warmup
                if arm == "A1":
                    one_step(c1, d0["prior"][i:i + 1], e1)
                elif arm == "A2":
                    one_step(c1, None, e1)
                elif arm == "A3_K5":
                    k_step(c1, e1, 5)
                else:
                    k_step(c1, e1, 10)
                continue
            t1 = time.perf_counter()
            if arm == "A1":
                one_step(c1, d0["prior"][i:i + 1], e1)
            elif arm == "A2":
                one_step(c1, None, e1)
            elif arm == "A3_K5":
                k_step(c1, e1, 5)
            else:
                k_step(c1, e1, 10)
            ts.append((time.perf_counter() - t1) * 1000.0)
        arr = np.asarray(ts, dtype=np.float64)
        np.savez(LAT / ("lat_%s.npz" % arm), t_ms=arr,
                 api=np.array(["time.perf_counter 只包住单窗推理调用 one_step/k_step（cond 预计算，"
                               "不含标准化与 reshape、不含磁盘 IO）——与 round2 G3 同口径"]),
                 warmup=np.int32(10), repeat=np.int32(1), threads=np.int32(1),
                 device=np.array(["CPU"]), unit=np.array(["ms"]), budget_ms=np.float64(16.7))
        p95[arm] = float(np.percentile(arr, 95))
    print("[G3] p95 " + "  ".join("%s=%.4f(round2 %.4f)" % (a, p95[a], ROUND2_REF["g3_p95"][a]) for a in ARMS))
    print("[G3] ratio K5/one-step = %.3f (round2 2.00)" % (p95["A3_K5"] / max(p95["A2"], 1e-9)))

    meta = {
        "what": "round3 数组块（PREREG_round3 v6 §5）：ε 5 次 + G3 计时原始数组",
        "weights": {"path": str(W_FILE.relative_to(BASE)).replace("\\", "/"),
                    "bytes": W_FILE.stat().st_size, "sha256": w_sha},
        "truth": {"file": "truth_heldout.npz", "sha256": truth_sha, "shape": list(truth.shape),
                  "dtype": "float32", "definition": "a_true=(post-factual)[:8,BODY]"},
        "eps_impl": "np.random.RandomState(es).randn(W,96)，W=600，与 round1/round2 eval_arms 同顺序",
        "standardize": {"xmu_xsd_from": "weights_ep3200.npz", "ysd_ymu_from": "weights_ep3200.npz",
                        "restore": "pred_phys = pred_std*ysd + ymu"},
        "delta_r2": "1 - sum((pred-truth)^2)/sum((truth-mean)^2)（2.1 同式）",
        "eps_r2_mean_by_arm": per_eps,
        "eps_spread": spreads,
        "round2_reference_eps_spread": ROUND2_REF["eps_spread"],
        "latency": {"files": ["latency/lat_%s.npz" % a for a in ARMS],
                    "n": 600, "warmup": 10, "repeat": 1, "threads": 1,
                    "p95_ms": p95, "round2_reference_p95_ms": ROUND2_REF["g3_p95"],
                    "note": "ε 逐位对账；G3 只比 p50/p95 量级与 K5/一步比值方向，不作逐位断言"},
        "wall_s": float(time.perf_counter() - t0),
    }
    mpath = ARR / "eps_meta.json"
    mpath.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("[OUT] eps_meta.json %d B %s" % (mpath.stat().st_size, sha256(mpath)[:16]))
    print("[DONE] wall = %.1f s" % meta["wall_s"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
