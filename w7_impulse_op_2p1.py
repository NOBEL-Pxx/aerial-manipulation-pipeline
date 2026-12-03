# -*- coding: utf-8 -*-
"""w7_impulse_op_2p1.py -- 2.1 E=Q̃·V 根因脉冲算子（控制域适配）+ 离线验证

协议：results/w7_impulse_op_2p1/protocol.json（跑前冻结）。
接口契约（Coder 2.1 管线，results/w7_oswam_2p1/protocol.md §4）：
    E_predict(ctx, U_do, N=8) -> [N, 28]  未标准化响应 Δ̂（列口径）

本模块只读复用：module2_control.estimate_corpus_base_matrices_control（未改）、
上游 module5_manipulation.unified_pulse_space_manipulation（toy 对拍）、
E2 语料 seed_1106/1107/1108（未改）。不修改任何旧脚本。
"""
import json
import os
import sys

import numpy as np
import torch

BASE = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划"
E2 = os.path.join(BASE, "results", "causal_yaw90_e2")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
sys.path.insert(0, BASE)
sys.path.insert(0, CORE)

from module2_control import estimate_corpus_base_matrices_control  # noqa: E402
from module5_manipulation import unified_pulse_space_manipulation  # noqa: E402

CH = ["joint_pan", "joint_lift", "joint_elbow", "joint_wrist_flex", "joint_wrist_roll",
      "joint_gripper", "pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z",
      "roll", "pitch", "yaw", "rate_x", "rate_y", "rate_z",
      "com_x", "com_y", "com_z", "torque_x", "torque_y", "torque_z",
      "rotor_0", "rotor_1", "rotor_2", "rotor_3"]
POS = [6, 7, 8]
ATT = [12, 13, 14]
BODY = list(range(6, 18))
POSY = [0, 1, 2]          # Yh 为 12 通道 BODY 子集内的位置索引
ATTY = [6, 7, 8]          # 姿态索引（roll/pitch/yaw）
ALLY = list(range(12))
N = 8
OUT = os.path.join(BASE, "results", "w7_impulse_op_2p1")

# 全局算子状态（fit 后可用，供 E_predict 契约）
_G = {"G0": None, "G1": None, "U0": None, "M": None, "B": None, "sd": None,
      "ACTX": None, "ORDER": None, "MIX": None}


def load_seed(seed):
    z = np.load(os.path.join(E2, "seed_%d" % seed, "long_steps.npz"))
    schema = json.load(open(os.path.join(E2, "seed_%d" % seed, "schema.json"),
                            encoding="utf-8"))
    return z, schema


def ctx_vec(cond):
    return np.array([1., *cond["target"][:5], cond["height"]])


def windows_of(z, cfgs):
    """与 w7_actiongen.load_windows 同口径：首 8 帧施加命令 + 首 8 帧响应 Δ。"""
    post, fact = z["post"], z["factual"]
    applied, fapp = z["applied_target"], z["factual_applied_target"]
    meta = z["metadata"]
    sel = np.isin(meta[:, 0], list(cfgs))
    delta = (post - fact)[sel]
    X0 = fact[sel, 0]
    Ua = applied[sel][:, :N]
    Ud = (applied - fapp)[sel][:, :N]          # 配对 do-剂量
    Y = delta[:, :N, BODY]
    return X0, Ua, Ud, Y


def fit_B(zs):
    """训练配置：du(标准化) -> 状态增量(标准化) 最小二乘，与旧 W7 同拟合式。"""
    B_all = []
    for z in zs:
        delta = z["post"] - z["factual"]
        meta = z["metadata"]
        dmu = delta.mean(axis=(0, 1), keepdims=True)
        dsd = delta.std(axis=(0, 1), keepdims=True).clip(1e-9)
        xs = (delta - dmu) / dsd
        cmd = z["applied_target"] - z["factual_applied_target"]
        du60 = np.diff(np.concatenate([np.zeros((cmd.shape[0], 1, 6)), cmd], axis=1),
                       axis=1)
        du60 = du60[:, :59] / dsd[0, 0, :6]
        dxx = xs[:, 1:] - xs[:, :-1]
        B_all.append(np.linalg.lstsq(du60.reshape(-1, 6), dxx.reshape(-1, 28),
                                     rcond=None)[0])
    return np.mean(B_all, axis=0)


def fit_G(delta_sel):
    """池化/逐配置两步块辨识（与 E2/W7 同参）。返回 (G0, G1) numpy。"""
    dmu = delta_sel.mean(axis=(0, 1), keepdims=True)
    dsd = delta_sel.std(axis=(0, 1), keepdims=True).clip(1e-9)
    xs = (delta_sel - dmu) / dsd
    R0, R1, G0, G1 = estimate_corpus_base_matrices_control(
        torch.from_numpy(xs.astype(np.float64)).unsqueeze(-1),
        channel_names=CH, lmbda_law=0.05, integrator_prior=True)
    return G0.numpy(), G1.numpy()


def delta_r2(pred, true, chans):
    p = pred[..., chans].reshape(-1, len(chans))
    t = true[..., chans].reshape(-1, len(chans))
    res = p - t
    den = np.sum((t - t.mean(axis=0)) ** 2)
    return float(1 - np.sum(res ** 2) / max(den, 1e-12))


def predict_with(G0, G1, B, sd, Ud, order, mix, damp=None):
    """脉冲链：h_0 = mix? MIX_MAT·e : e；h_{l+1} = M·h_l；Δ̂[t]=Σ_{k≤t} h_{t−k}。
    order（列口径一步转移）: 'U0G1' | 'G1U0' | 'TG'（=U0ᵀG1ᵀ，旧 w7 行链
    r@(G1@U0) 与上游公式的行口径列等价）；damp: None | 0.9（旧 ρ 阻尼 hack）。"""
    U0 = np.linalg.inv(np.eye(28) - G0)
    if order == "U0G1":
        M, MX = U0 @ G1, U0
    elif order == "G1U0":
        M, MX = G1 @ U0, U0
    else:  # TG
        M, MX = U0.T @ G1.T, U0.T
    if damp is not None:
        rho = np.abs(np.linalg.eigvals(M)).max()
        if rho > damp:
            M = M * (damp / rho)
    out = np.zeros((len(Ud), N, 28))
    for i in range(len(Ud)):
        du = np.diff(np.concatenate([np.zeros((1, 6)), Ud[i]], axis=0), axis=0)
        acc = np.zeros((N, 28))
        for k in range(N):
            e = B.T @ (du[k] / sd[:6])
            h = (MX @ e) if mix else e
            for l in range(N - k):
                acc[k + l] += h
                h = M @ h
        out[i] = acc * sd
    return out


def do_algebra_col(q, G, clamp_node, clamp_val, lock):
    """上游公式 (32)-(34) 的列口径实现（与 module5 数值对拍用）。
    q: [B, D, d]；G: [D, D]。"""
    I = np.eye(G.shape[0])
    V = I - G
    U_old = np.linalg.inv(V)
    e = np.einsum("ji,bjd->bid", V, q)              # 上游行口径的列等价：e = Vᵀ q
    G_do = G.copy()
    G_do[:, clamp_node] = 0.0
    e_do = e.copy()
    e_do[:, clamp_node, :] = clamp_val.reshape(1, -1)
    U_do = np.linalg.inv(I - G_do)
    q_cf = np.einsum("ji,bjd->bid", U_do, e_do)     # 上游行口径的列等价：q_cf = U_doᵀ e_do
    if lock:
        is_desc = np.abs(U_old[clamp_node, :]) > 1e-5
        is_desc[clamp_node] = True
        q_cf = np.where(is_desc.reshape(1, G.shape[0], 1), q_cf, q)
    return q_cf


class IdGauge:
    def forward_rotate(self, q):
        return q

    def inverse_rotate(self, q):
        return q


def E_predict(ctx, U_do, N_steps=8):
    """接口契约：ctx 7 维（W3 口径）、U_do [N,6] 配对 do-剂量 -> [N,28] 未标准化响应。"""
    g = _G
    if g["ORDER"] is None:
        raise RuntimeError("operators not fitted")
    if g["ACTX"] is not None:
        M = np.einsum("k,kij->ij", np.asarray(ctx, dtype=np.float64), g["ACTX"])
    else:
        M = g["M"]
    du = np.diff(np.concatenate([np.zeros((1, 6)), U_do], axis=0), axis=0)
    acc = np.zeros((N_steps, 28))
    for k in range(N_steps):
        e = g["B"].T @ (du[k] / g["sd"][:6])
        h = (g["MX"] @ e) if g["MX"] is not None else e
        for l in range(N_steps - k):
            acc[k + l] += h
            h = M @ h
    return acc * g["sd"]


def decode_plan(ctx, target_delta, n_steps=8, du_max=0.02, chans=None, mode="h0"):
    """2.2 逆映射解码（协议 §2 口径）：给定目标响应 Δ_target（默认 BODY 12 通道、
    chans 可指定关节 [0..5] 等绝对 28 通道索引，未标准化），求 du [N,6]（do-剂量）
    使预测响应逼近目标，盒约束 |du| ≤ du_max（0.02 rad/帧）。

    mode:
      h0（v2 默认）：同帧注入块逆映射——关节通道是命令驱动的外生节点，其响应由
        同帧注入项 B 决定（E2 两阶段图：命令计划开关→响应节点）；du[k] =
        (diag(sd_c)·B[:,chans]ᵀ·diag(1/sd_u))⁻¹·tgt[k]，逐帧 + 盒约束。
        reason：v1 全链 lstsq 对关节通道病态（M=G1@U0 链把 ramp 暂态当作状态
        持久性，48 维解跨帧符号交替，离线实测 du 符号 40% 与目标相悖）；升级为
        同帧逆映射并保留 full_lstsq 作对照（README 记录）。
      full_lstsq（v1，留档）：min ‖du‖² s.t. L·du ≈ tgt（全链）。
    """
    g = _G
    if g["ORDER"] is None:
        raise RuntimeError("operators not fitted")
    if chans is None:
        chans = BODY
    chans = list(chans)
    tgt = np.asarray(target_delta, dtype=np.float64)[:n_steps, :]
    if tgt.shape[1] != len(chans):
        raise ValueError("target_delta 列数与 chans 不匹配")
    if mode == "h0":
        # 同帧注入块：resp[j] = Σ_i B[i,j]·(sd[j]/sd[i])·du[i] → L0 [len(chans), 6]
        ratio = g["sd"][chans][None, :] / g["sd"][:6, None]      # [1, len_c] / [6, 1]
        L0 = (g["B"][:, chans] * ratio).T                         # [6, len_c] -> [len_c, 6]
        du = np.stack([np.clip(np.linalg.lstsq(L0, tgt[k], rcond=None)[0],
                               -du_max, du_max) for k in range(n_steps)])
        return du
    if g["ACTX"] is not None:
        M = np.einsum("k,kij->ij", np.asarray(ctx, dtype=np.float64), g["ACTX"])
    else:
        M = g["M"]
    # 线性映射 L：du_flat [N*6] -> pred_flat [N*len(chans)]
    L = np.zeros((n_steps * len(chans), n_steps * 6))
    for k in range(n_steps):
        for j in range(6):
            du = np.zeros((n_steps, 6))
            du[k, j] = 1.0
            acc = np.zeros((n_steps, 28))
            for kk in range(n_steps):
                e = g["B"].T @ (du[kk] / g["sd"][:6])
                h = (g["MX"] @ e) if g["MX"] is not None else e
                for l in range(n_steps - kk):
                    acc[kk + l] += h
                    h = M @ h
            L[:, k * 6 + j] = (acc[:, chans] * g["sd"][chans]).reshape(-1)
    du_flat = np.linalg.lstsq(L, tgt.reshape(-1), rcond=None)[0]
    return np.clip(du_flat.reshape(n_steps, 6), -du_max, du_max)


def save_operators(path):
    """导出冻结算子（G0/G1/U0/M/B/sd/ACTX/MX/ORDER/MIX）供 2.2 runner 离线加载。"""
    g = _G
    if g["ORDER"] is None:
        raise RuntimeError("operators not fitted")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    np.savez(path, G0=g["G0"], G1=g["G1"], U0=g["U0"], M=g["M"], B=g["B"],
             sd=g["sd"], ACTX=(g["ACTX"] if g["ACTX"] is not None
                               else np.zeros((1, 1, 1))),
             MX=(g["MX"] if g["MX"] is not None else np.zeros((1, 1))))
    with open(path + ".meta.json", "w", encoding="utf-8") as f:
        json.dump(dict(order=g["ORDER"], mix=g["MIX"], actx_present=g["ACTX"] is not None,
                      channels=CH, contract="E_predict(ctx, U_do, N=8) -> [N,28]"),
                  f, ensure_ascii=False, indent=2)


def load_operators(path):
    """加载 save_operators 导出的冻结算子到模块状态 _G。"""
    z = np.load(path)
    meta = json.load(open(path + ".meta.json", encoding="utf-8"))
    _G.update(G0=z["G0"], G1=z["G1"], U0=z["U0"], M=z["M"], B=z["B"], sd=z["sd"],
              ACTX=(z["ACTX"] if meta["actx_present"] else None),
              MX=(z["MX"] if meta["mix"] else None),
              ORDER=meta["order"], MIX=meta["mix"])
    return meta


def main():
    torch.manual_seed(0)
    np.random.seed(0)
    zs_tr, sc_tr = [], []
    for s in (1106, 1107):
        z, sc = load_seed(s)
        zs_tr.append(z)
        sc_tr.append(sc)
    z_h, sc_h = load_seed(1108)

    # ---- 训练口径统计（与旧 W7 相同来源）----
    D_tr = np.concatenate([z["post"] - z["factual"] for z in zs_tr])
    sd = D_tr.std(axis=(0, 1)).clip(1e-9)

    # ---- B：命令增量 -> 状态增量（训练配置全 60 步）----
    B = fit_B(zs_tr)

    # ---- 池化 G0/G1（训练配置）----
    delta_tr = D_tr
    G0, G1 = fit_G(delta_tr)
    V0 = np.eye(28) - G0
    U0 = np.linalg.inv(V0)

    # ---- c1 往返恒等：E = Q̃·V0 → E·U0 重建 Q̃ ----
    dmu = D_tr.mean(axis=(0, 1), keepdims=True)
    dsd = D_tr.std(axis=(0, 1), keepdims=True).clip(1e-9)
    Qt = (D_tr - dmu) / dsd
    E_field = Qt @ V0                            # 列口径：E = V0ᵀ Q̃ ≡ Q̃·V0（行等价）
    Qt_rec = E_field @ U0                        # 列口径：Q̃ = U0ᵀ E ≡ E·U0（行等价）
    c1 = float(np.abs(Qt_rec - Qt).max())

    # ---- c2 顺序裁定（留出 1108 cfg 40-49，全窗位置+姿态 R²；修订后 6 候选）----
    X0h, Uah, Udh, Yh = windows_of(z_h, list(range(40, 50)))
    cands = {}
    for order in ("U0G1", "G1U0", "TG"):
        for mix in (True, False):
            pred = predict_with(G0, G1, B, sd, Udh, order, mix)
            r2p = delta_r2(pred[..., BODY], Yh, POSY)
            r2a = delta_r2(pred[..., BODY], Yh, ATTY)
            cands["%s_mix%d" % (order, int(mix))] = {
                "r2_full_pos": r2p, "r2_full_att": r2a,
                "score": 0.5 * (r2p + r2a)}
    winner = max(cands, key=lambda k: cands[k]["score"])
    ORDER, MIX = winner.split("_mix")
    MIX = bool(int(MIX))
    # 修订前 4 候选的原始数字（协议修订前的预注册运行，留档不改）
    cands_pre = {
        "U0G1_mix1": {"score": 0.30717475257587323},
        "U0G1_mix0": {"score": 0.20261938076231095},
        "G1U0_mix1": {"score": 0.33461808334779436},
        "G1U0_mix0": {"score": 0.33951979135646787}}

    # ---- c4 旧 ρ 阻尼 hack 对照（winner 代数，留出）----
    pred_damp = predict_with(G0, G1, B, sd, Udh, ORDER, MIX, damp=0.9)
    r2_damp = delta_r2(pred_damp[..., BODY], Yh, ALLY)
    pred_nodamp = predict_with(G0, G1, B, sd, Udh, ORDER, MIX)
    r2_nodamp = delta_r2(pred_nodamp[..., BODY], Yh, ALLY)

    # ---- c5 位形条件化（W3 口径：逐配置辨识 + 上下文线性）----
    per_cfg = {}
    for z, sc in zip(zs_tr, sc_tr):
        delta = z["post"] - z["factual"]
        meta = z["metadata"]
        ctxs = {c: ctx_vec(cond) for c, cond in enumerate(sc["conditions"])}
        for c in range(40):
            sel = np.isin(meta[:, 0], [c])
            G0c, G1c = fit_G(delta[sel])
            U0c = np.linalg.inv(np.eye(28) - G0c)
            if ORDER == "U0G1":
                Mc = U0c @ G1c
            elif ORDER == "G1U0":
                Mc = G1c @ U0c
            else:
                Mc = U0c.T @ G1c.T
            per_cfg.setdefault(c, []).append((Mc, ctxs[c]))
    cfg_ids = sorted(per_cfg)
    Amat = np.stack([np.mean([m for m, _ in per_cfg[c]], axis=0) for c in cfg_ids])
    Cmat = np.stack([per_cfg[c][0][1] for c in cfg_ids])
    ACTX = np.zeros((7, 28, 28))
    for i in range(28):
        for j in range(28):
            ACTX[:, i, j] = np.linalg.lstsq(Cmat, Amat[:, i, j], rcond=None)[0]
    ctx_h = {int(m): ctx_vec(sc_h["conditions"][int(m)])
             for m in set(z_h["metadata"][:, 0].astype(int))}
    # 逐窗用各自配置的条件化 M(ctx)
    pred_ctx = np.zeros((len(Udh), N, 28))
    if ORDER == "U0G1":
        MX_p = U0
    elif ORDER == "G1U0":
        MX_p = U0
    else:
        MX_p = U0.T
    for i in range(len(Udh)):
        m_cfg = int(z_h["metadata"][i, 0])
        Mctx = np.einsum("k,kij->ij", ctx_h[m_cfg], ACTX)
        du = np.diff(np.concatenate([np.zeros((1, 6)), Udh[i]], axis=0), axis=0)
        acc = np.zeros((N, 28))
        for k in range(N):
            e = B.T @ (du[k] / sd[:6])
            h = (MX_p @ e) if MIX else e
            for l in range(N - k):
                acc[k + l] += h
                h = Mctx @ h
        pred_ctx[i] = acc * sd
    r2_ctx = delta_r2(pred_ctx[..., BODY], Yh, ALLY)
    edge_spread = float(np.mean([np.linalg.norm(Amat[i] - Amat.mean(0))
                                 for i in range(len(Amat))]))

    # ---- c3 toy node_clamp 与上游 module5 数值对拍 ----
    T, M_, d = 2, 5, 1
    D = T * M_
    rng = np.random.default_rng(0)
    Gt = rng.normal(0, 0.05, (D, D))
    Gt = np.tril(Gt, -1) + 0.1 * np.eye(D)     # 自环保可逆（上游图允许自环）
    rho_t = np.abs(np.linalg.eigvals(Gt)).max()
    if rho_t > 0.5:
        Gt = Gt * (0.5 / rho_t)
    q_toy = rng.normal(0, 1, (1, T, M_, d)).astype(np.float64)
    cv = rng.normal(0, 1, (d,)).astype(np.float64)
    diffs = {}
    for lock in (False, True):
        up = unified_pulse_space_manipulation(
            torch.from_numpy(q_toy), IdGauge(), torch.from_numpy(Gt),
            mode="node_clamp", clamp_node=3, clamp_val=torch.from_numpy(cv),
            lock_non_descendants=lock)[0].numpy()
        mine = do_algebra_col(q_toy.reshape(1, D, d), Gt, 3, cv, lock)
        diffs[lock] = float(np.abs(up.reshape(1, D, d) - mine).max())

    # ---- c6 契约形状 ----
    if ORDER == "U0G1":
        M_win, MX_win = U0 @ G1, U0
    elif ORDER == "G1U0":
        M_win, MX_win = G1 @ U0, U0
    else:
        M_win, MX_win = U0.T @ G1.T, U0.T
    _G.update(G0=G0, G1=G1, U0=U0, M=M_win, MX=(MX_win if MIX else None),
              B=B, sd=sd, ACTX=ACTX, ORDER=ORDER, MIX=MIX)
    out_sh = E_predict(ctx_h[40], Udh[0]).shape
    c6 = (tuple(out_sh) == (N, 28))

    result = {
        "task": "2.1 E=Q̃·V 根因脉冲算子（控制域适配）+ 离线验证",
        "created": "2026-11-07",
        "corpus": {"train": ["seed_1106 cfg0-39", "seed_1107 cfg0-39"],
                   "held": "seed_1108 cfg40-49"},
        "c1_roundtrip": {"max_abs_diff": c1, "pass": c1 < 1e-9},
        "c2_order_check": {
            "candidates": cands, "winner": winner,
            "tie_rule": "(U0G1, mix1) 并列优先（validate_prior 契约）",
            "amendment": ("候选集由 4 扩为 6：补入 TG=U0ᵀG1ᵀ 转置族（旧 w7 行链 "
                          "r@(G1@U0) 与上游公式 32-34 行口径的列等价），原 4 候选数字"
                          "见 c2_pre_amendment（协议修订前的预注册运行，不改）"),
            "c2_pre_amendment": cands_pre},
        "c3_node_clamp_fidelity": {"max_abs_diff_vs_upstream": diffs,
                                   "pass": max(diffs.values()) < 1e-6},
        "c4_no_damping": {"held_r2_with_damp": r2_damp,
                          "held_r2_no_damp": r2_nodamp,
                          "delta": r2_nodamp - r2_damp},
        "c5_conditioning": {"held_r2_pooled": r2_nodamp,
                            "held_r2_ctx": r2_ctx,
                            "edge_spread_fro_mean": edge_spread},
        "c6_contract": {"shape": list(out_sh), "pass": c6},
        "gates_pass": bool(c1 < 1e-9 and c6 and max(diffs.values()) < 1e-6),
        "E_predict_contract": "E_predict(ctx, U_do, N=8) -> [N,28] 未标准化",
        "honesty": ("约化两阶段图上与线性响应模拟代数等价（E2 已声明）；不主张 CausalPhi "
                    "独有预测精度收益；旧 W7 数字只作对照不改写")
    }
    os.makedirs(OUT, exist_ok=True)
    if not os.environ.get("W7_OP_SAVE_ONLY"):
        with open(os.path.join(OUT, "result.json"), "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    for k in ("c1_roundtrip", "c2_order_check", "c3_node_clamp_fidelity",
              "c4_no_damping", "c5_conditioning", "c6_contract"):
        print("### %s: %s" % (k, json.dumps(result[k], ensure_ascii=False)))
    print("### gates_pass =", result["gates_pass"])
    print("### DONE")
    return _G


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--save":
        # 只导出冻结算子，不重写 result.json（result.json 已签核）
        os.environ["W7_OP_SAVE_ONLY"] = "1"
        _ = main()
        save_operators(sys.argv[2] if len(sys.argv) > 2
                       else os.path.join(OUT, "operators.npz"))
        print("### operators saved")
    else:
        main()
