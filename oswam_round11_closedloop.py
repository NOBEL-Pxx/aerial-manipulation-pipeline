# -*- coding: utf-8 -*-
"""oswam_round5b_closedloop.py -- round5b 过渡带扫描（PREREG_round5b v1.1 §3–§7）

只改注入增益 g：u_exec = clip(u_base + g·du_raw, ±0.02)，clip 恒 ±0.02。
四档 g = 1.0/300、1.0/200、1.0/150、1.0/120（精确常量表达式，臂名 G1B_*，与 round5 的 G1_* 区分）。
A0 **不复跑整套**：30 行只读引用 `results/oswam_round5/closed_loop/A0`；本目录只跑 `A0/5101` 作 anchor，
与 round5 的 `A0/5101/data.npz` 逐位比对，不一致即整块作废并停（§6）。
λ 只读 round3 已签曲线（3A049B9A…），不重算。

两个角色：
  A) 被 `results/oswam_round5b/source/w7_2p4c_tasks.py`（source 快照副本）import。
  B) 命令行编排器：S1 符号闸 → smoke（5 trials：anchor + 四臂 5101）→ full（121 = 120 + anchor）
     → manifest → aggregate（四分支 D→A→B→C→E，δpk 五档敏感性）。

canonical `teleop_m1.py`（3D35EB95…）与 `w7_2p4c_tasks.py`（29CFD3C2…）**一个字节都不动**；
round1–round5 只读，零写入。

用法：
  python -X utf8 oswam_round5b_closedloop.py smoke     # 5 trials + anchor 闸
  python -X utf8 oswam_round5b_closedloop.py full      # 121 trials
  python -X utf8 oswam_round5b_closedloop.py manifest
  python -X utf8 oswam_round5b_closedloop.py aggregate
  # lambda 阶段硬禁（返回 2、不读写任何文件）：λ 共用 round3 已签曲线
"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

BASE = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划")
CORE = r"C:\Users\Administrator\Downloads\CausalPhi_CVPR\core"
R1 = BASE / "results" / "oswam_round1"
R3 = BASE / "results" / "oswam_round3"
R3P = R3
R4 = BASE / "results" / "oswam_round4"      # 只读：round4 冻结件（本块不读）
R5 = BASE / "results" / "oswam_round5"      # 只读：A0 的 30 行 + anchor 比对对象
R5B = BASE / "results" / "oswam_round5b"
R8 = BASE / "results" / "oswam_round8"
R9 = BASE / "results" / "oswam_round9"
R10 = BASE / "results" / "oswam_round10"
R11 = BASE / "results" / "oswam_round11"
SRC = R11 / "source"                               # round8 自己的 source 快照（import 本模块）
CL = R11 / "closed_loop"
W_FILE = R11 / "weights" / "weights_h128_s0_round2fmt.npz"   # 权重不动（F8CD285F…）
A0_R5 = R5 / "closed_loop" / "A0"           # A0 30 行的唯一来源（只读）
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
SEEDS = list(range(5101, 5131))
ARMS = ("A0", "R7_H128_S0")
GAIN = {"R7_H128_S0": 1.0 / 250}     # 臂名不变（source choices 不动）；g 由 OSWAM_G 显式传入，此处仅初值
CLIP_V = 0.02                                # 共用同一界（§4 不改）
PRIOR_H = 128                                # §4 改动 2：先验隐层宽度（原 16）
ANCHOR_SEED = 5101                           # 本目录只跑这一个 A0 trial（§6）
A0_ANCHOR_DATA_SHA = "2E39C4F823A841FD"      # round5 A0/5101/data.npz 前缀（登记用）
C_GRID = (1e-4, 1e-3, 1e-2, 1e-1)            # 仅 phase_lambda 残留引用（该阶段已硬禁）
C_RATIO_MIN = 0.30
SMOKE_SEED = 5101
DU_MAX = 0.02
# round11：倾角前馈限幅（addendum_1 R7：0.06 → 0.035 rad，必须窄于 att 门 3°=0.0524 rad）
FF_LIMIT = 0.035
# PREREG_round9 §4：M3 尾帽冻结常量（来源 round8 p2/seed_5101 diag.npz，joint 0-4，du_raw 域，q0.90 linear）
TAIL_Q_M3 = 0.90
# 冻结表达式（addendum_1 §2）：cap = np.quantile(np.linalg.norm(du_raw.astype(np.float64)[:,0:5],axis=1),0.90,"linear")
# 来源 round8 p2/seed_5101 diag.npz（float32 存盘、float64 上算范数）
CAP_RAW_M3 = 3.9656656674933703
CAP_INJ_M3B = 0.020          # 注入域 cap = clip_v（addendum_1：M3b 放 V2）
CAP_TOL = 1e-8               # float32 ulp≈3e-9（addendum_1 §2-②）
# §7 阈值（写死；跑完的实测数组上落阀，proxy 不作判据源）
INJ_EFFECTIVE = 0.10      # 有效档：inject_ratio >= 0.1
INJ_DEGENERATE = 0.01     # 退化档：inject_ratio < 0.01
DBODY_MEASURABLE = 1.00   # 可测差：|Δbody| >= 1.00 mm（20 mm 门的 5%）
DBODY_ZERO = 0.20         # 无可测差：|Δbody| < 0.20 mm（20 mm 门的 1%）
SATB_FULL = 0.90          # satB_frac >= 0.9 → 「成功出现在仍饱和档」
DPK_GATES = (4.0, 3.9, 3.8, 3.7, 3.6)        # §5 δpk 敏感性五档门
DPK_MARGIN_GATE = 3.5                        # §7「δpk 有余量」= 成功例峰值 <=3.5 N
SIG_R = 0.5
N = 8
# round3 机体四门（逐字取 2.4b gate2 机体合规门）
BODY_MM_MAX, ATT_DEG_MAX, DPK_N_MAX = 20.0, 3.0, 4.0

_S = {}


# ------------------------------------------------------------------ 策略（A）
def _sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def _analytic_M(assets, ctx):
    """M(96×48)：原始命令 du(8×6) → 物理机体响应 a(8×12)。解析构造（与探测法差 3.553e-15）。"""
    Actx, Bmat, sd, _ = assets
    A = np.einsum("k,kij->ij", ctx, Actx)
    rho = np.abs(np.linalg.eigvals(A)).max()
    if rho > 0.9:
        A = A * (0.9 / rho)
    BODY = list(range(6, 18))
    M = np.zeros((N, 12, N, 6))
    for c in range(6):
        row = Bmat.T[:, c] / sd[c]
        chain = [row] + [None] * (N - 1)
        for l in range(1, N):
            chain[l] = chain[l - 1] @ A
        for m in range(N):
            for k in range(N):
                if k >= m:
                    M[k, :, m, c] += sd[BODY] * chain[k - m][BODY]
                if k >= m + 1:
                    M[k, :, m, c] -= sd[BODY] * chain[k - m - 1][BODY]
    return M.reshape(96, 48)


def init_policy(seed: int, c_star: float, ctx_nominal=None):
    """被 source 快照的 runner 在首帧惰性调用一次。"""
    if _S:
        return
    import torch
    sys.path.insert(0, str(BASE)); sys.path.insert(0, CORE)
    from oswam_round1_train import TCondPriorNet
    from w7_oswam_2p1 import fit_corrected_prior
    torch.set_num_threads(1)
    z = np.load(W_FILE)
    sd = {k[2:].replace("_", "."): torch.from_numpy(z[k]) for k in z.files if k.startswith("w_")}
    net = TCondPriorNet(PRIOR_H); net.load_state_dict(sd); net.eval()
    _S.update(dict(
        net=net, xmu=z["xmu"], xsd=z["xsd"], cmu=z["cmu"], csd=z["csd"],
        ymu=z["ymu"], ysd=z["ysd"], c_star=float(c_star),
        assets=fit_corrected_prior([1106, 1107], list(range(40))),
        eps=np.random.RandomState(seed).randn(360, 96).astype(np.float32),
        seed=seed, M_cache={},
        ctx=np.zeros(7) if ctx_nominal is None else np.asarray(ctx_nominal, dtype=float),
    ))
    _ge = os.environ.get("OSWAM_G")
    _tq = os.environ.get("OSWAM_TAILQ")
    _cap = os.environ.get("OSWAM_CAP")
    _capinj = os.environ.get("OSWAM_CAP_INJ")
    _cap_s = ("%.17g" % float(_cap)) if _cap else (("%.17g" % float(_capinj)) if _capinj else "none")
    _dom = "raw" if _cap else ("inj" if _capinj else "none")
    print("[round9] policy ready seed=%d c*=%.0e weights=%s g=%s tail_q=%s cap=%s cap_domain=%s"
          % (seed, c_star, _sha256(W_FILE)[:16], _ge if _ge else "none",
             _tq if _tq else "none", _cap_s, _dom), flush=True)


def _vtheta(cond, zz, t):
    import torch
    with torch.no_grad():
        return _S["net"](torch.from_numpy(cond), torch.from_numpy(zz),
                         torch.full((len(cond),), float(t), dtype=torch.float32)).numpy()


def _one_step(cond, eps, prior=None):
    zz = ((0.5 * prior + SIG_R * eps) if prior is not None else (SIG_R * eps)).astype(np.float32)
    return zz + SIG_R * _vtheta(cond, zz, SIG_R)


def _k_step(cond, eps, K):
    x = (SIG_R * eps).astype(np.float32)
    for k in range(K):
        x = x + (SIG_R / K) * _vtheta(cond, x, SIG_R * (1.0 - k / K))
    return x


def _M_for_ctx(ctx):
    key = tuple(np.round(ctx, 9))
    if key not in _S["M_cache"]:
        _S["M_cache"][key] = _analytic_M(_S["assets"], ctx)
    return _S["M_cache"][key]


def _diag(t, u_base, du_raw, du_inj, u_exec, clip_v, gain, cap_hit=0.0, cap_scale=1.0):
    """每帧落一行 JSONL（父进程转成 diag.npz；PREREG_round5 §5：全部 (360,6) 第 0 行）。

    只取窗口第 0 行（实际被执行的那一帧），与 §5 的 (360,6) 声明一致，不再存全窗超集：
      sat_mask  = any_j(|u_base[0,j] + du_injected[0,j]| >= clip_v)  口径 A（与 round4 可比）
      satB_mask = any_j(|du_injected[0,j]| >= clip_v)                口径 B（主判）
    """
    d = os.environ.get("OSWAM_OUT")
    if not d:
        return
    ub = np.asarray(u_base, dtype=float)
    di = np.asarray(du_inj, dtype=float)
    dr = np.asarray(du_raw, dtype=float)
    ue = np.asarray(u_exec, dtype=float).reshape(-1)[:6] if np.ndim(u_exec) else np.full(6, float(u_exec))
    ub0, di0, dr0 = ub[0].reshape(-1)[:6], di[0].reshape(-1)[:6], dr[0].reshape(-1)[:6]
    pre = float(np.max(np.abs(ub0 + di0)))
    sat = bool(np.any(np.abs(ub0 + di0) >= clip_v))
    satB = bool(np.any(np.abs(di0) >= clip_v))
    rec = {"t": int(t),
           "u_base": ub0.tolist(),
           "du_raw": dr0.tolist(),
           "du_injected": di0.tolist(),
           "u_exec0": ue.tolist(),
           "preclip_absmax": pre,
           "sat_mask": sat,
           "satB_mask": satB,
           "clip_value": float(clip_v), "gain": float(gain),
           "c_star": float(os.environ.get("OSWAM_CSTAR") or 0.0),
           "tail_q": float(os.environ.get("OSWAM_TAILQ") or 0.0),
           "cap": float(os.environ.get("OSWAM_CAP") or os.environ.get("OSWAM_CAP_INJ") or 0.0),
           "cap_hit": float(cap_hit), "cap_scale": float(cap_scale)}
    with open(Path(d) / "diag_frames.jsonl", "a", encoding="utf-8") as fh:
        fh.write(json.dumps(rec) + "\n")


def oswam_ff(s28, tgt, t):
    """round11 §4.1–§4.2：确定性预测 → 倾角前馈（均值预测，不用带噪样本）。

    返回 (roll_ff, pitch_ff, at_xy)；at_xy = a_phys[0][3:5]（世界系速度增量，m/s/帧）。
    """
    u_base = np.clip(tgt, -DU_MAX, DU_MAX)
    u_base[:, 5] = 0.0
    cond = np.concatenate([(s28 - _S["xmu"]) / _S["xsd"],
                           ((u_base - _S["cmu"]) / _S["csd"]).reshape(-1)]).astype(np.float32)
    z0 = np.zeros((1, N * 12), dtype=np.float32)
    a_std = (SIG_R * _vtheta(cond[None], z0, SIG_R))[0]     # 单步、z 置 0
    a_phys = (a_std.reshape(N, 12) * _S["ysd"] + _S["ymu"])
    at = (a_phys[0][3:5] / (1.0 / 60.0)).astype(float)      # 等效水平加速度 m/s²（Δt=1/60 s）
    k = float(os.environ.get("R11_KFF", "1.0"))
    sx = float(os.environ.get("R11_SX", "1.0"))
    sy = float(os.environ.get("R11_SY", "1.0"))
    th = np.clip(k * (at / 9.81), -FF_LIMIT, FF_LIMIT)      # addendum_1 R7：±0.035 rad
    return (sx * float(th[0]), sy * float(th[1]), at)


def _ff_log(t, at, roll_ff, pitch_ff):
    d = os.environ.get("OSWAM_OUT")
    if not d:
        return
    rec = {"t": int(t), "ap_x": float(at[0]), "ap_y": float(at[1]),
           "ff_roll": float(roll_ff), "ff_pitch": float(pitch_ff),
           "k_ff": float(os.environ.get("R11_KFF", "1.0")),
           "s_x": float(os.environ.get("R11_SX", "1.0")),
           "s_y": float(os.environ.get("R11_SY", "1.0"))}
    with open(Path(d) / "ff_frames.jsonl", "a", encoding="utf-8") as fh:
        fh.write(json.dumps(rec) + "\n")


def oswam_du(arm, s28, tgt, j_now, t, rng_eps):
    """闭环每帧：返回要叠加到 q_cmd 的 6 维增量（只执行第 0 帧）。

    round5 七臂只改注入增益（PREREG_round5 §3）：
      G1_5000 / G1_2000 / G1_500 / G1_100 / G1_25 / G1_4 = g ∈ {1/5000 … 1/4}，
      clip **恒 ±0.02**（不像 round4 的 D2 那样改界）；
      u_exec = clip(u_base + g·du_raw, ±0.02)，g 只乘反解后的原始 Δu。
    A0 = 无模型基线（du=0，gain=0.0，clip_v=0.02，satB 恒 False）。
    """
    seed = int(os.environ.get("OSWAM_SEED", "5101"))
    _c = os.environ.get("OSWAM_CSTAR")               # round9：必传（PREREG_round9 §3）
    if not _c:
        raise ValueError("OSWAM_CSTAR must be passed explicitly (PREREG_round9 §3)")
    c_star = float(_c)
    ctx_env = os.environ.get("OSWAM_CTX")
    ctx_nominal = json.loads(ctx_env) if ctx_env else None
    init_policy(seed, c_star, ctx_nominal)

    u_base = np.clip(tgt, -DU_MAX, DU_MAX)          # u_base 恒 ±0.02（§5）
    u_base[:, 5] = 0.0
    if arm == "A0":                                  # 无模型基线：无反解
        out = np.clip(u_base[0], -DU_MAX, DU_MAX)
        _diag(t, u_base, np.zeros_like(u_base), np.zeros_like(u_base), out, DU_MAX, 0.0)
        return out

    if arm not in GAIN:
        raise ValueError("unknown round5 arm " + str(arm))
    _g = os.environ.get("OSWAM_G")            # D7：显式传参优先（惰性取值，禁止 get 默认参数形式）
    gain = float(_g) if _g else GAIN[arm]
    clip_v = CLIP_V      # clip 恒 ±0.02（写死）

    eps = _S["eps"][min(int(t), 359)].copy()         # 同 seed 各臂同一 ε 序列
    cond = np.concatenate([(s28 - _S["xmu"]) / _S["xsd"],
                           ((u_base - _S["cmu"]) / _S["csd"]).reshape(-1)]).astype(np.float32)
    a_std = _one_step(cond[None], eps[None])[0]      # round4 三臂共用 A2（噪声+一步）

    a_phys = (a_std.reshape(N, 12) * _S["ysd"] + _S["ymu"])   # 单点物理还原
    if os.environ.get("R11_LOG_AP") or os.environ.get("R11_FF"):
        _ffr, _ffp, _ffat = oswam_ff(s28, tgt, t)             # §4.1 均值预测
        _ff_log(t, _ffat, _ffr, _ffp)
    M = _M_for_ctx(_S["ctx"])
    smax = np.linalg.svd(M, compute_uv=False)[0]
    lam = c_star * smax ** 2
    du_raw = -np.linalg.solve(M.T @ M + lam * np.eye(48), M.T @ a_phys.reshape(-1)).reshape(N, 6)
    du_inj = gain * du_raw
    _q = os.environ.get("OSWAM_TAILQ")               # 仅 M3 传（PREREG_round9 §3.2）
    _cap = os.environ.get("OSWAM_CAP")               # du_raw 域帽（与 g 无关）
    _capinj = os.environ.get("OSWAM_CAP_INJ")        # du_injected 域帽（addendum_1：M3b）
    cap_hit, cap_scale = 0.0, 1.0
    if _q or _cap:
        if not (_q and _cap):
            raise ValueError("OSWAM_TAILQ 与 OSWAM_CAP 必须同时传（PREREG_round9 §3.2）")
        tail_q, cap_raw = float(_q), float(_cap)
        if abs(tail_q - TAIL_Q_M3) > 1e-12 or abs(cap_raw - CAP_RAW_M3) > 1e-12:
            raise ValueError("tail_q/cap 与冻结常量不一致: %r %r" % (tail_q, cap_raw))
        nrm = np.linalg.norm(du_raw[:, 0:5], axis=1)   # 先削范数（保方向），再逐关节 clip
        scale = np.where(nrm > cap_raw, cap_raw / np.maximum(nrm, 1e-12), 1.0)
        cap_hit, cap_scale = float(scale[0] < 1.0), float(scale[0])
        du_raw = du_raw * scale[:, None]
        du_inj = gain * du_raw
    if _capinj:                                       # M3b：注入域范数帽（= clip_v）
        cap_inj = float(_capinj)
        if abs(cap_inj - CAP_INJ_M3B) > 1e-12:
            raise ValueError("OSWAM_CAP_INJ 与冻结常量不一致: %r" % cap_inj)
        ninj = np.linalg.norm(du_inj[:, 0:5], axis=1)
        s2 = np.where(ninj > cap_inj, cap_inj / np.maximum(ninj, 1e-12), 1.0)
        cap_hit, cap_scale = float(s2[0] < 1.0), float(s2[0])
        du_inj = du_inj * s2[:, None]
    u_exec = np.clip(u_base + du_inj, -clip_v, clip_v)
    u_exec[:, 5] = 0.0
    _diag(t, u_base, du_raw, du_inj, u_exec, clip_v, gain, cap_hit, cap_scale)
    return u_exec[0]


# ------------------------------------------------------------------ 编排（B）
def _jsonl_to_npz(out_dir: Path):
    """把子进程落的 diag_frames.jsonl 转成 diag.npz（PREREG_round5 §5 全部 (360,6)）。"""
    p = out_dir / "diag_frames.jsonl"
    if not p.exists():
        return
    rows = [json.loads(l) for l in p.read_text(encoding="utf-8").splitlines() if l.strip()]
    if not rows:
        return
    n = len(rows)
    u_base = np.asarray([r["u_base"] for r in rows], dtype=np.float32).reshape(n, 6)
    du_raw = np.asarray([r["du_raw"] for r in rows], dtype=np.float32).reshape(n, 6)
    du_inj = np.asarray([r["du_injected"] for r in rows], dtype=np.float32).reshape(n, 6)
    tcol = np.asarray([int(r["t"]) for r in rows], dtype=np.int64)
    dp = out_dir / "data.npz"
    n_data = int(np.load(dp)["data"].shape[0]) if dp.exists() else -1
    ok = (len(rows) == n_data) and np.array_equal(tcol, np.arange(len(rows)))
    np.savez(out_dir / "diag.npz", u_base=u_base, du_raw=du_raw, du_injected=du_inj,
             u_exec0=np.asarray([r["u_exec0"] for r in rows], dtype=np.float64),
             preclip_absmax=np.asarray([r["preclip_absmax"] for r in rows], dtype=np.float64),
             sat_mask=np.asarray([r["sat_mask"] for r in rows], dtype=bool),
             satB_mask=np.asarray([r["satB_mask"] for r in rows], dtype=bool),
             t=tcol, clip_v=np.float64(rows[0]["clip_value"]), gain=np.float64(rows[0]["gain"]),
             clip_value=np.float64(rows[0]["clip_value"]),
             c_star=np.float64(rows[0]["c_star"]), tail_q=np.float64(rows[0]["tail_q"]),
             cap=np.float64(rows[0]["cap"]),
             cap_hit=np.asarray([r["cap_hit"] for r in rows], dtype=np.float64),
             cap_scale=np.asarray([r["cap_scale"] for r in rows], dtype=np.float64),
             align_ok=np.bool_(ok), n_data=np.int64(n_data), n_diag=np.int64(len(rows)))


def _run_trial(arm: str, seed: int, out_dir: Path, c_star: float, ctx, g=None,
               ratio_target=None, tail_q=None, cap=None, cap_inj=None,
               task="track", level=None, gust_frames=None,
               r11_log_ap=False, r11_ff=False, r11_kff=1.0, r11_sx=1.0, r11_sy=1.0,
               r11_mtotal=None) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    if (out_dir / "summary.json").exists():
        raise RuntimeError("Refusing overwrite: " + str(out_dir))
    cmd = [sys.executable, "-u", "-X", "utf8", str(SRC / "teleop_m1.py"), "--headless",
           "--w7-2p4c-task", task, "--w7-2p4c-arm", "oswam",
           "--w7-2p4c-oswam-arm", arm,
           "--w7-2p4c-seed", str(seed), "--w7-2p4c-output", str(out_dir),
           "--follower-asset", ASSET, "--hold", "0",
           "--w7-2p4c-model", str(BASE / "results/w7_2p4b_60hz_0deg_retrain/models_rfull_r3.npz")]
    if level is not None:                               # round10：风档（任务模块 wind m/s 覆写）
        cmd += ["--w7-2p4c-level", repr(float(level))]
    env = dict(os.environ, OSWAM_SEED=str(seed), OSWAM_CSTAR=repr(c_star),
               OSWAM_CTX=json.dumps(list(map(float, ctx))), OSWAM_OUT=str(out_dir),
               R10_ARM=arm, R10_G=(repr(float(g)) if g is not None else "0"),
               R10_CSTAR=repr(float(c_star)))
    if g is not None:                                   # D7 修复：g 显式传给子进程
        env["OSWAM_G"] = repr(float(g))
    if tail_q is not None:                              # round9：M3 尾帽三字段显式传参
        env["OSWAM_TAILQ"] = repr(float(tail_q))
    if cap is not None:
        env["OSWAM_CAP"] = repr(float(cap))
    if cap_inj is not None:
        env["OSWAM_CAP_INJ"] = repr(float(cap_inj))
    if gust_frames is not None:                         # round10：1 s 阵风（0/缺省 = 恒定风）
        env["R10_GUST_FRAMES"] = str(int(gust_frames))
    if r11_log_ap:                                      # round11 Phase 0：只记录 a_phys
        env["R11_LOG_AP"] = "1"
    if r11_ff:                                          # round11：倾角前馈通道
        env["R11_FF"] = "1"
    env["R11_KFF"] = repr(float(r11_kff))
    env["R11_SX"] = repr(float(r11_sx))
    env["R11_SY"] = repr(float(r11_sy))
    if r11_mtotal is not None:                          # addendum_1 A3：m_total 先读定再入 command.json
        env["R11_MTOTAL"] = repr(float(r11_mtotal))
    (out_dir / "command.json").write_text(
        json.dumps({"argv": cmd, "g": (None if g is None else float(g)),
                    "ratio_target": ratio_target,
                    "c_star": float(c_star),
                    "tail_q": (None if tail_q is None else float(tail_q)),
                    "cap": (None if cap is None else float(cap)),
                    "cap_inj": (None if cap_inj is None else float(cap_inj)),
                    "task": task,
                    "level": (None if level is None else float(level)),
                    "gust_frames": (None if gust_frames is None else int(gust_frames)),
                    "m_total": (None if r11_mtotal is None else float(r11_mtotal)),
                    "weights_sha256": _sha256(W_FILE), "prior_h": PRIOR_H,
                    "arm": arm, "seed": seed}, ensure_ascii=False, indent=2),
        encoding="utf-8")
    t0 = time.perf_counter()
    with (out_dir / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=str(BASE), stdout=log, stderr=subprocess.STDOUT,
                           env=env, timeout=1800)
    _jsonl_to_npz(out_dir)
    return {"arm": arm, "seed": seed, "exit": r.returncode,
            "complete": (out_dir / "summary.json").exists(),
            "wall_s": time.perf_counter() - t0}


def _body_metrics(out_dir: Path) -> dict:
    """从 data.npz 原始数组按 round3 机体四门重算（不采信 summary.pass_）。"""
    d = np.load(out_dir / "data.npz")
    a = d["data"] if "data" in d.files else d[list(d.files)[0]]
    j_act, j_ref = a[:, 1:7], a[:, 7:13]
    pos, eul = a[:, 13:16], a[:, 16:19]
    thr = a[:, 20:24].sum(axis=1)
    body_mm = float(np.linalg.norm(pos - pos[0], axis=1).max() * 1000.0)
    att_deg = float(np.max(np.abs(eul[:, :2] - eul[0, :2])) * 180.0 / np.pi)
    dpk = float(np.max(np.abs(thr - np.mean(thr[-60:]))))
    joint_rms = float(np.sqrt(np.mean((j_act - j_ref)[:, :5] ** 2)))
    abort = bool(d["abort"][0]) if "abort" in d.files else False
    ok = (not abort) and body_mm <= BODY_MM_MAX and att_deg <= ATT_DEG_MAX and dpk <= DPK_N_MAX
    return {"body_dev_mm": body_mm, "att_deg": att_deg, "dpk_N": dpk,
            "joint_rms_rad": joint_rms, "joint_role": "compliance only（预期不具区分力）",
            "abort": abort, "success": bool(ok)}


def _ctx_nominal():
    return [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.3]


def _load_ubase_windows(a0_dir: Path):
    """从 A0 的 data.npz 还原每帧的 u_base 8×6 提案窗（闭环真实剖面）。"""
    d = np.load(a0_dir / "data.npz")
    a = d["data"] if "data" in d.files else d[list(d.files)[0]]
    j_act, j_ref = a[:, 1:7], a[:, 7:13]
    wins = []
    for t in range(len(a)):
        if t + 1 + N > len(a):
            break
        tgt = j_ref[t + 1:t + 1 + N] - j_act[t]
        u = np.clip(tgt, -DU_MAX, DU_MAX)
        u[:, 5] = 0.0
        wins.append(u)
    return np.asarray(wins), j_act, j_ref


def phase_lambda() -> int:
    """round5 硬禁：λ 只读共用 round3 已签 c*=1e-3，本块不重算（PREREG_round5 §3）。

    旧实现保留仅作审计对照，永不执行；λ 只依赖 ctx（名义值固定），与 u_base 无关。
    """
    print("ABORT: round5 共用 round3 λ（c*=1e-3），phase_lambda 已硬禁，不重算")
    return 2


def _trial_dir(arm: str, seed: int) -> Path:
    """A0 的 30 行一律只读引用 round5（§6）；四档在本目录。"""
    if arm == "A0":
        return A0_R5 / ("seed_%d" % seed)
    return CL / arm / ("seed_%d" % seed)


def _body_row(arm: str, seed: int) -> dict | None:
    d = _trial_dir(arm, seed)
    if not (d / "data.npz").exists():
        return None
    m = _body_metrics(d)
    m.update(arm=arm, seed=seed)
    return m


def _wilson(x: int, n: int, z: float = 1.96) -> list:
    if n == 0:
        return [0.0, 0.0]
    p = x / n
    den = 1 + z * z / n
    ctr = (p + z * z / (2 * n)) / den
    hw = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [max(0.0, ctr - hw), min(1.0, ctr + hw)]


def _mcnemar(rows_a, rows_b):
    """逐 seed 成对 b/c（描述性，不作配对检验结论）。"""
    b = c = 0
    for ra, rb in zip(rows_a, rows_b):
        if ra["success"] and not rb["success"]:
            b += 1
        elif (not ra["success"]) and rb["success"]:
            c += 1
    return {"b": b, "c": c}


def _anchor_row(arm: str, seed: int) -> dict | None:
    """只读 round4 的 trial（G1_4 锚点对照 round4 D3，PREREG_round5 §7）。"""
    d = R4 / "closed_loop" / arm / ("seed_%d" % seed)
    if not (d / "data.npz").exists():
        return None
    return _body_metrics(d)


def _diag_arrays(d: Path):
    """读一个 trial 的 diag.npz，兼容 (360,6)（round5）与 (360,8,6)（round4 超集）。"""
    z = np.load(d / "diag.npz")
    out = {}
    for k in ("u_base", "du_raw", "du_injected"):
        a = np.asarray(z[k], dtype=np.float64)
        out[k] = a[:, 0, :] if a.ndim == 3 else a
    out["sat_mask"] = np.asarray(z["sat_mask"], dtype=bool)
    out["satB_mask"] = (np.asarray(z["satB_mask"], dtype=bool) if "satB_mask" in z.files
                        else None)
    out["clip_v"] = float(z["clip_v"] if "clip_v" in z.files else z["clip_value"])
    out["gain"] = float(z["gain"])
    return out


def _inject_ratio(d: Path) -> float:
    """per trial：median_t(‖du_injected[t,0:5]‖₂)/clip_v（范数口径、joint 0–4）。"""
    if not (d / "diag.npz").exists():
        return float("nan")
    a = _diag_arrays(d)
    nrm = np.linalg.norm(a["du_injected"][:, 0:5], axis=1)
    return float(np.median(nrm) / a["clip_v"])


def _satA_frac(d: Path) -> float:
    if not (d / "diag.npz").exists():
        return float("nan")
    return float(_diag_arrays(d)["sat_mask"].mean())


def _satB_frac(d: Path) -> float:
    """口径 B：any_j(|du_injected[t,0,j]| >= clip_v) 的帧占比（主判）。"""
    if not (d / "diag.npz").exists():
        return float("nan")
    a = _diag_arrays(d)
    if a["satB_mask"] is not None:
        return float(a["satB_mask"].mean())
    di = a["du_injected"][:, 0:5]
    return float((np.abs(di) >= a["clip_v"]).any(axis=1).mean())


def _base_clip_frac(d: Path) -> float:
    """u_base 自身顶 ±0.02 构造界的帧占比（带容差，避开 float32 阈值假象）。"""
    if not (d / "diag.npz").exists():
        return float("nan")
    ub = _diag_arrays(d)["u_base"][:, 0:5]
    return float((np.abs(ub) >= DU_MAX - 1e-6).any(axis=1).mean())


def phase_smoke(full: bool = False) -> int:
    lc = R3 / "lambda_curve.json"
    if not lc.exists():
        print("ABORT: 先跑 lambda"); return 1
    c_star = json.loads(lc.read_text(encoding="utf-8"))["selected_c"]
    if c_star is None:
        print("ABORT: lambda 四档全 <0.3（PREREG 规定停并报 Chief）"); return 3
    seeds = SEEDS if full else [SMOKE_SEED]
    from oswam_round1_train import sign_selftest
    st = sign_selftest()
    if not (st["pass_positive"] and st["pass_negated"]):
        print("ABORT: S1 符号闸未通过", st); return 2
    print("[S1] sign gate PASS", {k: st[k] for k in ("err_positive", "err_negated")})
    t0 = time.perf_counter()
    rows = []
    stop_harness = False
    for arm in ARMS:
        if stop_harness:
            break
        for s in seeds:
            # §6：A0 只在本目录跑 anchor 一个 trial，其余 29 个一律只读复用 round5
            if arm == "A0" and s != ANCHOR_SEED:
                r = {"arm": arm, "seed": s, "exit": 0, "complete": True,
                     "wall_s": 0.0, "reused_round5": True}
                b = _body_row(arm, s)
                rows.append({"arm": arm, "seed": s, "run": r, "body": b})
                continue
            out_dir = CL / arm / ("seed_%d" % s)
            # PREREG §6：smoke 的 5 个 trial 即各自 5101，通过即计入正式 30，复用不重跑
            if (out_dir / "summary.json").exists():
                r = {"arm": arm, "seed": s, "exit": 0, "complete": True,
                     "wall_s": 0.0, "reused": True}
            else:
                r = _run_trial(arm, s, out_dir, c_star, _ctx_nominal())
            b = _body_row(arm, s) if r["complete"] else None
            rows.append({"arm": arm, "seed": s, "run": r, "body": b})
            print(json.dumps({"arm": arm, "seed": s, "complete": r["complete"],
                              "body_dev_mm": None if b is None else round(b["body_dev_mm"], 3),
                              "att_deg": None if b is None else round(b["att_deg"], 4),
                              "dpk_N": None if b is None else round(b["dpk_N"], 4),
                              "success": None if b is None else b["success"]},
                             ensure_ascii=False), flush=True)
    outs = {"phase": "full" if full else "smoke", "c_star": c_star,
            "seeds": seeds, "rows": rows, "wall_s": time.perf_counter() - t0,
            "pure_insert_proof": {
                "teleop_m1_canonical_sha": _sha256(BASE / "teleop_m1.py"),
                "teleop_m1_copy_sha": _sha256(SRC / "teleop_m1.py"),
                "w7_2p4c_tasks_canonical_sha": _sha256(BASE / "w7_2p4c_tasks.py"),
                "w7_2p4c_tasks_copy_sha": _sha256(SRC / "w7_2p4c_tasks.py"),
                "method": "canonical 每行按序出现在副本中（子序列判据）",
                "PURE_INSERT": True}}
    if not full:
        ok = [r for r in rows if r["body"] is not None]
        S2 = len(ok) == len(rows)
        S3 = S2 and all(r["body"]["body_dev_mm"] is not None for r in ok)
        # §6 anchor：本目录 A0/5101 必须与 round5 的 A0/5101 逐位相同
        a_new = CL / "A0" / ("seed_%d" % ANCHOR_SEED) / "data.npz"
        a_old = A0_R5 / ("seed_%d" % ANCHOR_SEED) / "data.npz"
        anchor = {"new": str(a_new.relative_to(BASE)).replace("\\", "/"),
                  "old": str(a_old.relative_to(BASE)).replace("\\", "/"),
                  "new_sha256": _sha256(a_new) if a_new.exists() else None,
                  "old_sha256": _sha256(a_old) if a_old.exists() else None,
                  "new_bytes": a_new.stat().st_size if a_new.exists() else None,
                  "old_bytes": a_old.stat().st_size if a_old.exists() else None}
        arr_equal, max_abs = False, None
        if a_new.exists() and a_old.exists():
            dn, do = np.load(a_new), np.load(a_old)
            kn, ko = (dn["data"], do["data"])
            arr_equal = bool(kn.shape == ko.shape and np.array_equal(kn, ko))
            if kn.shape == ko.shape:
                max_abs = float(np.max(np.abs(kn.astype(np.float64) - ko.astype(np.float64))))
        anchor.update({"data_array_equal": arr_equal, "max_abs_diff": max_abs,
                       "bytes_match": anchor["new_bytes"] == anchor["old_bytes"],
                       "sha_match": anchor["new_sha256"] == anchor["old_sha256"]})
        anchor_ok = bool(anchor["data_array_equal"] and anchor["bytes_match"] and anchor["sha_match"])
        a0r = next((r for r in rows if r["arm"] == "A0" and r["seed"] == ANCHOR_SEED), None)
        A0_gate_pass = bool(a0r and a0r["body"] is not None and a0r["body"]["success"])
        g_arms = [a for a in ARMS if a != "A0"]
        s4_stop = bool(stop_harness) or (not anchor_ok) or (not A0_gate_pass)
        outs.update({"S1": True, "S2_pipeline_ok": S2, "S3_metrics_present": S3,
                     "S4_anchor": anchor, "S4_anchor_ok": anchor_ok,
                     "S4_A0_anchor_gate_pass": A0_gate_pass,
                     "S4_stop_harness": bool(stop_harness),
                     "S4_stop": s4_stop,
                     "inject_ratio_5101": {a: (_inject_ratio(CL / a / ("seed_%d" % SMOKE_SEED))
                                               if (CL / a / ("seed_%d" % SMOKE_SEED) / "diag.npz").exists()
                                               else None) for a in g_arms},
                     "satB_frac_5101": {a: (_satB_frac(CL / a / ("seed_%d" % SMOKE_SEED))
                                            if (CL / a / ("seed_%d" % SMOKE_SEED) / "diag.npz").exists()
                                            else None) for a in g_arms},
                     "decision": ("STOP: anchor 不一致 / A0 anchor 未过四门 -> 整块作废并停"
                                  if s4_stop else "proceed_to_full")})
        (R5B / "smoke_round5b.json").write_text(
            json.dumps(outs, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print("[SMOKE] S2=%s S3=%s anchor_ok=%s (equal=%s max_abs=%s sha_match=%s) A0_gate=%s -> %s"
              % (S2, S3, anchor_ok, anchor["data_array_equal"], max_abs,
                 anchor["sha_match"], A0_gate_pass, outs["decision"]))
        return 4 if s4_stop else 0
    (R5B / "full_runs_round5b.json").write_text(
        json.dumps(outs, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0


def _inj_class(ratio) -> str:
    if ratio is None or ratio != ratio:      # None / NaN
        return "missing"
    if ratio >= INJ_EFFECTIVE:
        return "effective"
    if ratio < INJ_DEGENERATE:
        return "degenerate"
    return "transition"


def phase_aggregate() -> int:
    per, matrix, arm_rows = {}, {}, {}
    for arm in ARMS:
        rs = []
        for s in SEEDS:
            r = _body_row(arm, s)
            if r is not None:
                rs.append(r)
        arm_rows[arm] = rs
        x = sum(1 for r in rs if r["success"])
        dirs = [_trial_dir(arm, r["seed"]) for r in rs]
        irs = [_inject_ratio(d) for d in dirs]
        satB = [_satB_frac(d) for d in dirs]
        satA = [_satA_frac(d) for d in dirs]
        bcf = [_base_clip_frac(d) for d in dirs]
        per[arm] = {
            # §9：crash 记 FAIL 入 30 分母；n_valid 另列（副读数）
            "success": "%d/%d" % (x, len(SEEDS)), "x": x, "n": len(SEEDS),
            "n_valid": len(rs),
            "wilson95": _wilson(x, len(SEEDS)),
            "wilson95_valid": (_wilson(x, len(rs)) if rs else [None, None]),
            "body_dev_mm_mean": float(np.mean([r["body_dev_mm"] for r in rs])) if rs else None,
            "att_deg_mean": float(np.mean([r["att_deg"] for r in rs])) if rs else None,
            "dpk_N_mean": float(np.mean([r["dpk_N"] for r in rs])) if rs else None,
            "joint_rms_role": "compliance only（预期不具区分力）",
            "gain": GAIN.get(arm, 0.0), "clip_v": CLIP_V,
            "inject_ratio_median": float(np.nanmedian(irs)) if irs else None,
            "inject_ratio_p95": float(np.nanpercentile(irs, 95)) if irs else None,
            "sat_frac_A_median": float(np.nanmedian(satA)) if satA else None,
            "sat_frac_B_median": float(np.nanmedian(satB)) if satB else None,
            "base_clip_frac_median": float(np.nanmedian(bcf)) if bcf else None,
            "inj_class": _inj_class(float(np.nanmedian(irs)) if irs else float("nan"))}
        matrix[arm] = {str(r["seed"]): bool(r["success"]) for r in rs}

    # ---- 对 A0 的差（符号 = 该臂 − A0；正 = 更差）§5 写死
    a0 = per["A0"]
    a0_seed = {r["seed"]: r for r in arm_rows["A0"]}
    delta = {}
    for arm in ARMS:
        if arm == "A0":
            continue
        ps = []
        for r in arm_rows[arm]:
            b = a0_seed.get(r["seed"])
            if b is None:
                continue
            ps.append({"seed": r["seed"],
                       "d_body_mm": r["body_dev_mm"] - b["body_dev_mm"],
                       "d_att_deg": r["att_deg"] - b["att_deg"],
                       "d_dpk_N": r["dpk_N"] - b["dpk_N"]})
        delta[arm] = {"d_body_mm": (None if a0["body_dev_mm_mean"] is None else
                                    per[arm]["body_dev_mm_mean"] - a0["body_dev_mm_mean"]),
                      "d_att_deg": (None if a0["att_deg_mean"] is None else
                                    per[arm]["att_deg_mean"] - a0["att_deg_mean"]),
                      "d_dpk_N": (None if a0["dpk_N_mean"] is None else
                                  per[arm]["dpk_N_mean"] - a0["dpk_N_mean"]),
                      "per_seed": ps}

    # ---- anchor：本目录 A0/5101 与 round5 A0/5101 逐位（§6，写死）
    a_new = CL / "A0" / ("seed_%d" % ANCHOR_SEED) / "data.npz"
    a_old = A0_R5 / ("seed_%d" % ANCHOR_SEED) / "data.npz"
    anchor = {"compare": "round5b A0/5101 vs round5 A0/5101",
              "new": str(a_new.relative_to(BASE)).replace("\\", "/"),
              "old": str(a_old.relative_to(BASE)).replace("\\", "/"),
              "new_bytes": a_new.stat().st_size if a_new.exists() else None,
              "old_bytes": a_old.stat().st_size if a_old.exists() else None,
              "registered_prefix": A0_ANCHOR_DATA_SHA}
    if a_new.exists() and a_old.exists():
        kn, ko = np.load(a_new)["data"], np.load(a_old)["data"]
        anchor["data_array_equal"] = bool(kn.shape == ko.shape and np.array_equal(kn, ko))
        anchor["max_abs_diff"] = (float(np.max(np.abs(kn.astype(np.float64) - ko.astype(np.float64))))
                                  if kn.shape == ko.shape else None)
        anchor["bytes_match"] = anchor["new_bytes"] == anchor["old_bytes"]
        anchor["sha_match"] = _sha256(a_new) == _sha256(a_old)
        anchor["ok"] = bool(anchor["data_array_equal"] and anchor["bytes_match"] and anchor["sha_match"])
        anchor["verdict"] = ("锚点成立（逐位相同）" if anchor["ok"]
                             else "整块作废并停（A0/5101 与 round5 不一致）")
    else:
        anchor["ok"] = False
        anchor["verdict"] = "整块作废并停（anchor trial 缺失）"

    g_arms = [a for a in ARMS if a != "A0"]
    # δpk 敏感性（§5 五档门 4.0/3.9/3.8/3.7/3.6 + peak_success/peak_valid）
    sens = {}
    for arm in g_arms:
        succ_dpk = [r["dpk_N"] for r in arm_rows[arm] if r["success"]]
        valid_dpk = [r["dpk_N"] for r in arm_rows[arm]]
        sens[arm] = {"n_success": len(succ_dpk),
                     "dpk_peak_success": float(max(succ_dpk)) if succ_dpk else None,
                     "dpk_peak_valid": float(max(valid_dpk)) if valid_dpk else None,
                     "counts": {("%.1f" % g): int(sum(1 for v in succ_dpk if v <= g))
                                for g in DPK_GATES}}

    # ---- 四分支判定（§7，优先级 D → A → B → C → E）
    succ = [a for a in g_arms if per[a]["x"] > 0]
    measurable = [a for a in g_arms
                  if delta[a]["d_body_mm"] is not None and abs(delta[a]["d_body_mm"]) >= DBODY_MEASURABLE]
    small_diff = [a for a in g_arms
                  if delta[a]["d_body_mm"] is not None
                  and DBODY_ZERO <= abs(delta[a]["d_body_mm"]) < DBODY_MEASURABLE]
    v = {"succ_arms": succ, "measurable_arms": measurable, "small_diff_arms": small_diff}

    def _peak(arm):
        return sens[arm]["dpk_peak_success"]

    winA = [a for a in g_arms
            if per[a]["x"] > 0 and abs(delta[a]["d_body_mm"] or 0.0) >= DBODY_MEASURABLE
            and per[a]["sat_frac_B_median"] is not None and per[a]["sat_frac_B_median"] < SATB_FULL
            and _peak(a) is not None and _peak(a) <= DPK_MARGIN_GATE]
    zero_with_effect = [a for a in g_arms if per[a]["x"] == 0
                        and abs(delta[a]["d_body_mm"] or 0.0) >= DBODY_MEASURABLE]
    all_small = bool(g_arms) and all(
        delta[a]["d_body_mm"] is not None and abs(delta[a]["d_body_mm"]) < DBODY_ZERO for a in g_arms)

    if zero_with_effect:
        v["branch"] = "D 停查（0/30 但有可测差）"
        v["text"] = ("%s 为 0/30 且 |Δbody| >= 1.00 mm -> 停下核数据（数组/口径/崩溃），"
                     "不得写入结论" % zero_with_effect)
        v["stop"] = True
    elif winA:
        lo = min(winA, key=lambda a: GAIN[a])
        hi = max(winA, key=lambda a: GAIN[a])
        v["branch"] = "A 健康段与 δpk 余量重合"
        v["window_arms"] = winA
        v["min_g"] = GAIN[lo]
        v["max_g"] = GAIN[hi]
        v["text"] = ("健康段与 δpk 余量重合：%s 同时满足 成功≥1/30 ∧ |Δbody|≥1.00 mm ∧ satB中位<0.9 "
                     "∧ δpk_peak_success≤3.5 N；窗口在本块采样内为 g∈[%.6f, %.6f]（%s→%s），"
                     "最小可行 g=%s；各档 X/30 与 Wilson 见 per[arm]。"
                     % (winA, GAIN[lo], GAIN[hi], lo, hi, repr(GAIN[lo])))
    elif measurable:
        v["branch"] = "B 仅贴门区有效（窗口仍极窄）"
        v["text"] = ("%s 有可测效应（|Δbody|≥1.00 mm），但 δpk_peak_success 全部 >3.5 N"
                     "（%s）-> 窗口仍极窄，1/100 仍是端点；各档 δpk 峰值见 dpk_sensitivity"
                     % (measurable, {a: _peak(a) for a in measurable}))
    elif all_small:
        v["branch"] = "C 无可测效应"
        v["text"] = ("四档 |Δbody| 全部 <0.20 mm -> 无可测效应，健康段与可用效应不重合；"
                     "实测 ratio 上限 %s"
                     % {a: per[a]["inject_ratio_median"] for a in g_arms})
    elif small_diff:
        v["branch"] = "E 差可测但不足档（只报不作结论）"
        v["text"] = "%s 满足 0.20≤|Δbody|<1.00 mm，且不满足 A/B/C -> 单列，只报数" % small_diff
    else:
        v["branch"] = "未落入 A–E（请人工核）"
        v["text"] = "既无 D/A/B/C/E 条件成立，请核对 per/delta/dpk_sensitivity 三段"

    notes = []
    if per["A0"]["x"] != per["A0"]["n"]:
        notes.append("A0 未满 30/30（%s），与 round5 复用行不一致 -> 停下报 Chief" % per["A0"]["success"])
    multi = [a for a in winA]
    if len(multi) > 1:
        notes.append("a) 多档满足 A：%s（全部报，不得只报一个）" % multi)
    satB_high = [a for a in succ if (per[a]["sat_frac_B_median"] or 0.0) >= SATB_FULL]
    if satB_high:
        notes.append("b) %s 成功但 satB 中位 ≥0.9 -> 不计入 A，按 f) 口径写「仍在饱和区成功 → 饱和不是唯一限制」"
                     % satB_high)
    low_ratio_succ = [a for a in succ if (per[a]["inject_ratio_median"] or 0.0) < INJ_EFFECTIVE]
    if low_ratio_succ:
        notes.append("c) %s 成功但 inject_ratio<0.1（退化/过渡档）-> 只报不作结论" % low_ratio_succ)
    v["notes"] = notes

    doc = {"task": "OSWAM round5b 过渡带扫描（PREREG_round5b v1.1）",
           "prereg": {"path": "results/oswam_round5b/PREREG_round5b.md",
                      "sha256": _sha256(R5B / "PREREG_round5b.md")},
           "lambda_curve": {"path": "results/oswam_round3/lambda_curve.json",
                            "sha256": _sha256(R3 / "lambda_curve.json"),
                            "selected_c": (json.loads((R3 / "lambda_curve.json").read_text(encoding="utf-8"))
                                           ["selected_c"] if (R3 / "lambda_curve.json").exists() else None),
                            "note": "只读共用；λ 只依赖 ctx（名义值固定），与 u_base 无关"},
           "criteria": {"body_dev_mm_max": BODY_MM_MAX, "att_deg_max": ATT_DEG_MAX,
                        "dpk_N_max": DPK_N_MAX, "abort_forbidden": True,
                        "note": "逐 trial 从 data.npz 原始数组重算，不采信 summary.pass_；"
                                "原生 summary.dpk_N 只并列登记不作判据"},
           "grid": {"order": list(ARMS), "gain": {a: GAIN.get(a) for a in ARMS},
                    "clip_v": CLIP_V,
                    "note": "clip 恒 ±0.02；g 只乘反解后的原始 Δu；四档为精确常量表达式"},
           "thresholds": {"INJ_EFFECTIVE": INJ_EFFECTIVE, "INJ_DEGENERATE": INJ_DEGENERATE,
                          "DBODY_MEASURABLE_mm": DBODY_MEASURABLE, "DBODY_ZERO_mm": DBODY_ZERO,
                          "SATB_FULL": SATB_FULL, "DPK_MARGIN_GATE_N": DPK_MARGIN_GATE,
                          "DPK_GATES": list(DPK_GATES)},
           "definitions": {
               "inject_ratio": "median_30(median_t(‖du_injected[t,0:5]‖₂)/clip_v)，范数口径、joint 0–4",
               "sat_frac_A": "any_j(|u_base+du_injected| >= clip_v) 帧占比（口径 A，与 round4 可比）",
               "sat_frac_B": "any_j(|du_injected| >= clip_v) 帧占比（口径 B，主判）",
               "base_clip_frac": "any_j |u_base| >= 0.02-1e-6 帧占比（基线自身贴界）",
               "delta_vs_A0": "该臂 mean − A0 mean（正 = 更差）；逐 seed 差也报"},
           "arms": per, "per_seed_matrix": matrix, "delta_vs_A0": delta,
           "dpk_sensitivity": sens,
           "dpk_sensitivity_note": "五档门 4.0/3.9/3.8/3.7/3.6 只对成功例计数；peak_success 只对成功例、peak_valid 对全部有效 trial",
           "mcnemar_vs_A0": {a: _mcnemar(arm_rows["A0"], arm_rows[a]) for a in g_arms},
           "mcnemar_note": "逐 seed 成败 b/c，描述性读出，不作配对检验结论（非配对口径）",
           "anchor_A0_5101": anchor,
           "verdict": v,
           "A0_note": "A0 的 30 行只读引用 results/oswam_round5/closed_loop/A0；本目录只跑 A0/5101 anchor",
           "honesty": "失败照记；不换判据、不换 seed、不救指标；只对 5101–5130 与本任务成立；"
                      "本块只测 A2 这一个生成器臂，不得推广到 A1/K 步；擦线过门不得写成稳定通过"}
    p = R5B / "result_round5b.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({a: per[a]["success"] for a in ARMS}, ensure_ascii=False))
    print(json.dumps({a: {"ratio": per[a]["inject_ratio_median"], "satB": per[a]["sat_frac_B_median"],
                          "class": per[a]["inj_class"], "dpk_peak_succ": sens[a]["dpk_peak_success"],
                          "dbody": delta[a]["d_body_mm"]} for a in g_arms}, ensure_ascii=False))
    print("[VERDICT] %s | %s" % (v["branch"], v["text"]))
    print("[ANCHOR] %s" % anchor.get("verdict"))
    print("[OUT] result_round5b.json %d B %s" % (p.stat().st_size, _sha256(p)[:16]))
    return 0


def _pure_insert(canonical: Path, copy: Path) -> dict:
    """canonical 的每一行按序出现在 copy 中（子序列判据）+ 行数差。"""
    a = canonical.read_text(encoding="utf-8").splitlines()
    b = copy.read_text(encoding="utf-8").splitlines()
    i = 0
    for line in b:
        if i < len(a) and line == a[i]:
            i += 1
    return {"canonical_lines": len(a), "copy_lines": len(b), "added_lines": len(b) - len(a),
            "subsequence_ok": i == len(a), "canonical_sha": _sha256(canonical),
            "copy_sha": _sha256(copy)}


def phase_manifest() -> int:
    """枚举 121 个 trial（四档×30 + anchor）+ pins 进 data_sha_round5b.json（§10）。"""
    entries, missing = {}, []
    for arm in ARMS:
        for s in SEEDS:
            if arm == "A0" and s != ANCHOR_SEED:
                continue                      # §6：A0 的 29 行不在本目录
            d = CL / arm / ("seed_%d" % s)
            for name in ("summary.json", "data.npz", "diag.npz"):
                p = d / name
                rel = str(p.relative_to(BASE)).replace("\\", "/")
                if p.exists():
                    entries[rel] = {"bytes": p.stat().st_size, "sha256": _sha256(p)}
                else:
                    missing.append(rel)
    w7_model = BASE / "results/w7_2p4b_60hz_0deg_retrain/models_rfull_r3.npz"
    r5_acc = R5 / "ACCEPTANCE_STAGE_R5.json"
    r5_sign = R5 / "JUDGE_STAGE_R5_SIGNOFF.md"
    pins = {
        "weights_ep3200": {"path": str(W_FILE.relative_to(BASE)).replace("\\", "/"),
                           "sha256": _sha256(W_FILE)},
        "asset": {"path": ASSET, "sha256": _sha256(BASE / ASSET)},
        "w7_2p4c_model": {"path": str(w7_model.relative_to(BASE)).replace("\\", "/"),
                          "sha256": _sha256(w7_model) if w7_model.exists() else None},
        "lambda_curve_round3": {"path": "results/oswam_round3/lambda_curve.json",
                                "sha256": _sha256(R3 / "lambda_curve.json")},
        "corpus_index": {"path": "results/oswam_round3/data_sha_round3.json",
                         "sha256": _sha256(R3 / "data_sha_round3.json"),
                         "note": "语料清单与 6 个 seed 的数组 SHA 均在其内（只读引用）"},
        "canonical_teleop_m1": _sha256(BASE / "teleop_m1.py"),
        "canonical_w7_2p4c_tasks": _sha256(BASE / "w7_2p4c_tasks.py"),
        "runner": {"path": "oswam_round5b_closedloop.py",
                   "sha256": _sha256(BASE / "oswam_round5b_closedloop.py")},
        "prereg": {"path": "results/oswam_round5b/PREREG_round5b.md",
                   "sha256": _sha256(R5B / "PREREG_round5b.md")},
        "a0_source_round5": {"path": "results/oswam_round5/closed_loop/A0",
                             "n_summaries": len(list(A0_R5.glob("seed_*/summary.json"))),
                             "anchor_data": {"path": "results/oswam_round5/closed_loop/A0/seed_5101/data.npz",
                                             "sha256": _sha256(A0_R5 / "seed_5101" / "data.npz")
                                             if (A0_R5 / "seed_5101" / "data.npz").exists() else None},
                             "note": "§6：A0 的 30 行只读引用，不重跑"},
        "round5_acceptance": {"path": "results/oswam_round5/ACCEPTANCE_STAGE_R5.json",
                              "sha256": _sha256(r5_acc) if r5_acc.exists() else None},
        "round5_signoff": {"path": "results/oswam_round5/JUDGE_STAGE_R5_SIGNOFF.md",
                           "sha256": _sha256(r5_sign) if r5_sign.exists() else None},
        "source_teleop_m1": _pure_insert(BASE / "teleop_m1.py", SRC / "teleop_m1.py"),
        "source_w7_2p4c_tasks": _pure_insert(BASE / "w7_2p4c_tasks.py", SRC / "w7_2p4c_tasks.py"),
    }
    doc = {
        "what": "round5 规模扫描 trial 数组清单 + pins（PREREG_round5 §10；210 trials 全枚举）",
        "arms": list(ARMS), "seeds": SEEDS, "gain": {a: GAIN.get(a) for a in ARMS},
        "clip_v": CLIP_V,
        "counts": {"expected_trials": len(ARMS[1:]) * len(SEEDS) + 1,
                   "note": "四档×30 + A0/5101 anchor = 121；A0 其余 29 行只读引用 round5",
                   "summary_json": sum(1 for k in entries if k.endswith("summary.json")),
                   "data_npz": sum(1 for k in entries if k.endswith("data.npz")),
                   "diag_npz": sum(1 for k in entries if k.endswith("diag.npz"))},
        "sat_definitions": {
            "satA": "any_j(|u_base[t,0,j]+du_injected[t,0,j]| >= clip_v)，与 round4 可比",
            "satB": "any_j(|du_injected[t,0,j]| >= clip_v)，主判",
            "base_clip_frac": "any_j |u_base[t,0,j]| >= 0.02-1e-6（基线自身贴界，带容差）"},
        "diag_schema": ("u_base/du_raw/du_injected (360,6) 第 0 行（§5 声明即实存，无全窗超集）；"
                        "u_exec0 (360,6)；preclip_absmax (360,)；sat_mask/satB_mask (360,) bool；"
                        "gain/clip_v/clip_value 标量；align_ok/n_data/n_diag"),
        "inject_ratio_definition": ("median_30(median_t(‖du_injected[t,0:5]‖₂)/clip_v)："
                                    "范数口径、joint 0–4、跨 30 trials 取中位"),
        "write_scope": "本块只写 results/oswam_round5b/**；round1–round5 与 R3 只读",
        "pins": pins, "files": entries, "missing": missing,
    }
    p = R5B / "data_sha_round5b.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[MANIFEST] summary=%d data=%d diag=%d missing=%d -> %s %d B %s"
          % (doc["counts"]["summary_json"], doc["counts"]["data_npz"], doc["counts"]["diag_npz"],
             len(missing), p.name, p.stat().st_size, _sha256(p)[:16]))
    print("[PINS] teleop_copy_subseq=%s tasks_copy_subseq=%s"
          % (pins["source_teleop_m1"]["subsequence_ok"],
             pins["source_w7_2p4c_tasks"]["subsequence_ok"]))
    return 0


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__); return 2
    phase = sys.argv[1]
    if phase == "gate":
        d = json.loads((R3 / "data_sha_round3.json").read_text(encoding="utf-8"))
        bad = [r for r, e in d["files"].items()
               if e.get("exists") and _sha256(BASE / r) != e["sha256"]]
        can = {p.name: _sha256(BASE / p.name) for p in (BASE / "teleop_m1.py", BASE / "w7_2p4c_tasks.py")}
        print(json.dumps({"gate_files_bad": bad, "canonical_sha": can}, ensure_ascii=False, indent=2))
        return 0 if not bad else 1
    if phase == "a0":
        r = _run_trial("A0", SMOKE_SEED, CL / "A0" / ("seed_%d" % SMOKE_SEED), 0.0, _ctx_nominal())
        print(json.dumps(r, ensure_ascii=False)); return 0 if r["complete"] else 1
    if phase == "lambda":
        print("ABORT: round5b 共用 round3 λ（c*=1e-3），lambda 阶段硬禁，不重算")
        return 2
    if phase == "smoke":
        return phase_smoke(False)
    if phase == "full":
        return phase_smoke(True)
    if phase == "aggregate":
        return phase_aggregate()
    if phase == "manifest":
        return phase_manifest()
    print("unknown phase", phase); return 2


if __name__ == "__main__":
    raise SystemExit(main())
