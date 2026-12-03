# -*- coding: utf-8 -*-
"""w7_2p5_prior.py -- 2.5 因果先验正则消融：推理期先验注入钩子（默认 off）

协议：results/w7_2p5_prior_ablation/protocol.md（冻结 SHA
f0b9cf947fe260af82437709a90416df6fd6e40d31087f79ff4f4a3a4f613022）。

- 作用：给 2.4c 任务模块的修正器推理加「确定性先验混入」：
    z = (1−λ)·ā（标准化空间），|z| 按 3σ=1.5 裁剪；λ=0.5 冻结配方。
- 臂：causal = c2 冻结算子 h0 解码（operators.npz，order=G1U0/mix=false）；
      learned = 2.2b 学习先验（lW*）输出经精确仿射重表达入 r3 统计空间。
- 未启用（--w7-2p5-prior none）时返回全零——2.4c 冻结行为逐位不变。
- ctx 的 j0/高度在首次调用缓存（j_settle 代理），与 2.2b runner 口径一致。
"""
from pathlib import Path

import numpy as np

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
_HOME = Path(__file__).resolve().parent
_S = {}


def _load(ARGS):
    if _S:
        return _S
    _S["r3"] = np.load(str(_HOME / "results/w7_2p4_corr/models_r3.npz"))
    _S["p2"] = np.load(str(_HOME / "results/w7_threeway_2p2b/models.npz"))
    _S["lam"] = float(getattr(ARGS, "w7_2p5_lambda", 0.5) or 0.5)
    _S["arm"] = getattr(ARGS, "w7_2p5_prior", "none") or "none"
    _S["j0"] = None
    _S["zref"] = None
    if _S["arm"] == "causal":
        from w7_impulse_op_2p1 import load_operators
        load_operators(str(_HOME / "results/w7_impulse_op_2p1/operators.npz"))
    return _S


def _mlp(W1, b1, W2, b2, x):
    return W2 @ np.maximum(W1 @ x + b1, 0.0) + b2


def prior_z(ARGS, j_now, s28, tgt, ref_z=1.3):
    """返回推理 z（48 维标准化空间）；未启用时全零。"""
    arm = getattr(ARGS, "w7_2p5_prior", "none") or "none"
    if arm == "none":
        return np.zeros(48, np.float32)
    st = _load(ARGS)
    if st["j0"] is None:
        st["j0"] = np.asarray(j_now, np.float64)[:6].copy()
        st["zref"] = float(ref_z)
    r3 = st["r3"]
    dmu, dsd = r3["dmu"], r3["dsd"]
    tgt = np.asarray(tgt, np.float64)
    if arm == "causal":
        from w7_impulse_op_2p1 import decode_plan
        ctx = np.array([1., *st["j0"][:5], st["zref"]])
        du_phys = decode_plan(ctx, tgt[:, :5], n_steps=8, du_max=0.02,
                              chans=list(range(5))).reshape(-1)
        a3 = (du_phys - dmu) / dsd
    else:  # learned：2.2b 先验在 2.2b 统计空间前向，输出仿射重表达入 r3 空间
        p2 = st["p2"]
        cond2 = np.clip(np.concatenate([(np.asarray(s28) - p2["xmu"]) / p2["xsd"],
                                        ((tgt.reshape(-1) - p2["tmu"]) / p2["tsd"])]),
                        -5.0, 5.0).astype(np.float32)
        a2 = _mlp(p2["lW1"], p2["lb1"], p2["lW2"], p2["lb2"],
                  np.concatenate([cond2, np.zeros(48, np.float32)])).astype(np.float64)
        a3 = (a2 * p2["dsd"] + p2["dmu"] - dmu) / dsd
    z = (1.0 - st["lam"]) * a3
    return np.clip(z, -1.5, 1.5).astype(np.float32)
