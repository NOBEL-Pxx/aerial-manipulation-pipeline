# -*- coding: utf-8 -*-
"""w7_2p5_attr.py -- 2.5 可解释性维度：首步 du[0] 对 tgt[0] 的 5×5 臂关节雅可比比对

协议：results/w7_2p5_prior_ablation/protocol.md §3.3（冻结）。
- J_p = h0 解码闭式雅可比 = pinv(L0)[0:5, 0:5]（L0 构造同 w7_impulse_op_2p1.decode_plan）；
- J_c = B 臂（r3, z=0）修正器对 tgt[0,j] 的有限差分（δ=1e-4 物理单位），
  取 du[0,i] 差分，i,j ∈ 臂关节 0–4（gripper 排除）；
- 输入批 = 2.2b held seeds 5211–5212 全窗口；门槛 cosine≥0.5 且 top-5 重叠≥3/5；
- 输出：results/w7_2p5_prior_ablation/attr_result.json（新 schema，拒绝覆盖）。
"""
import json
import os
import sys

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
sys.path.insert(0, BASE)
from w7_impulse_op_2p1 import load_operators  # noqa: E402

CORPUS = os.path.join(BASE, "results", "w7_2p2b_corpus")
OUT = os.path.join(BASE, "results", "w7_2p5_prior_ablation")
SIG = 0.5
DELTA = 1e-4
HELD = [5211, 5212]


def main():
    r3 = np.load(os.path.join(BASE, "results/w7_2p4_corr/models_r3.npz"))
    xmu, xsd = r3["xmu"], r3["xsd"]
    tmu, tsd = r3["tmu"], r3["tsd"]
    dmu, dsd = r3["dmu"], r3["dsd"]
    W1, b1, W2, b2 = r3["cW1"], r3["cb1"], r3["cW2"], r3["cb2"]
    load_operators(os.path.join(BASE, "results/w7_impulse_op_2p1/operators.npz"))
    import w7_impulse_op_2p1 as op
    g = op._G

    # L0 构造（decode_plan h0 同式）：chans=0..4
    chans = list(range(5))
    ratio = g["sd"][chans][None, :] / g["sd"][:6, None]      # [6,5]
    L0 = (g["B"][:, chans] * ratio).T                         # [5,6]
    Jp = np.linalg.pinv(L0)[:5, :]                            # [5,5] ∂du/∂tgt

    def mlp(x):
        return W2 @ np.maximum(W1 @ x + b1, 0.0) + b2

    def du0(X0, Tgt):
        cond = np.concatenate([(X0 - xmu) / xsd,
                               ((Tgt.reshape(-1) - tmu) / tsd)])
        cond = np.clip(cond, -5.0, 5.0).astype(np.float32)
        z = np.zeros(48, np.float32)
        v = mlp(np.concatenate([cond, z]))                    # [48]
        du_norm = z - SIG * v
        du_phys = (du_norm * dsd + dmu).reshape(8, 6)
        return du_phys[0, :6].copy()

    Jc = np.zeros((5, 5))
    n = 0
    for s in HELD:
        z = np.load(os.path.join(CORPUS, "seed_%d" % s, "windows.npz"))
        X0s = z["X0"].astype(np.float64)
        Tgts = z["Tgt"].astype(np.float64)
        for i in range(len(X0s)):
            base = du0(X0s[i], Tgts[i])
            for j in range(5):
                tp = Tgts[i].copy()
                tp[0, j] += DELTA
                pert = du0(X0s[i], tp)
                Jc[:, j] += (pert[:5] - base[:5]) / DELTA
            n += 1
    Jc /= max(n, 1)

    a = Jp.reshape(-1)
    b = Jc.reshape(-1)
    cos = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12))
    idx_p = np.unravel_index(np.argsort(-np.abs(Jp), axis=None)[:5], Jp.shape)
    idx_c = np.unravel_index(np.argsort(-np.abs(Jc), axis=None)[:5], Jc.shape)
    top_p = set(zip(idx_p[0].tolist(), idx_p[1].tolist()))
    top_c = set(zip(idx_c[0].tolist(), idx_c[1].tolist()))
    overlap = len(top_p & top_c)
    out = dict(task="2.5 interpretability: first-step du0 vs tgt0 5x5 arm Jacobian",
               created="2026-11-07", n_windows=int(n), delta_rad=DELTA,
               J_prior=Jp.tolist(), J_corrector=Jc.tolist(),
               cosine=cos, top5_prior=sorted([list(x) for x in top_p]),
               top5_corrector=sorted([list(x) for x in top_c]),
               top5_overlap=int(overlap),
               gate=dict(cosine_ge_0p5=bool(cos >= 0.5),
                         top5_overlap_ge_3=bool(overlap >= 3),
                         pass_=bool(cos >= 0.5 and overlap >= 3)),
               honesty="Jp closed-form h0 pseudoinverse; Jc finite-diff through "
                       "r3 corrector at z=0; same held window batch (5211-5212)")
    path = os.path.join(OUT, "attr_result.json")
    if os.path.exists(path):
        raise RuntimeError("Refusing overwrite: " + path)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
    print("### attr: cosine=%.4f top5_overlap=%d/5 gate=%s"
          % (cos, overlap, out["gate"]["pass_"]))
    print("### DONE")


if __name__ == "__main__":
    main()
