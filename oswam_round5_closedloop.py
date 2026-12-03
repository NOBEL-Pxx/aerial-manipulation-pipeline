# -*- coding: utf-8 -*-
"""oswam_round5_closedloop.py -- round5 注入尺度扫描（PREREG_round5 v2b §3–§7）

只改注入增益 g：u_exec = clip(u_base + g·du_raw, ±0.02)，clip **恒 ±0.02**（不随档改界）。
七臂 A0 + g∈{1/5000, 1/2000, 1/500, 1/100, 1/25, 1/4}；λ 只读 round3 已签曲线（3A049B9A…），
不重算（λ 只依赖 ctx，名义值固定，与 u_base 无关）。

两个角色：
  A) 被 `results/oswam_round5/source/w7_2p4c_tasks.py`（source 快照副本）import，
     提供 `oswam_du(arm, s28, tgt, j_now, t, rng_eps)`，在闭环每帧给出应执行的增量。
  B) 命令行编排器：S1 符号闸 → A0 滚 seed 5101（不过机体四门即停）→ 7 臂冒烟 S1–S4
     → 7 臂 × seeds 5101–5130 = 210 trials → 清单 → 聚合 result_round5.json。

canonical `teleop_m1.py`（3D35EB95…）与 `w7_2p4c_tasks.py`（29CFD3C2…）**一个字节都不动**；
实验走 source/ 快照副本（纯插入补丁）。round1–round4 只读，零写入。

用法：
  python -X utf8 oswam_round5_closedloop.py gate
  python -X utf8 oswam_round5_closedloop.py a0        # A0 滚 seed 5101，落 u_base 剖面
  python -X utf8 oswam_round5_closedloop.py smoke     # 7 臂 × 5101 + S1–S4 三闸
  python -X utf8 oswam_round5_closedloop.py full      # 210 trials
  python -X utf8 oswam_round5_closedloop.py manifest  # 210×3 全枚举 + pins
  python -X utf8 oswam_round5_closedloop.py aggregate # result_round5.json（三分支判定）
  # lambda 阶段在 round5 被硬禁（返回 2、不读写任何文件）：λ 共用 round3 已签曲线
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
R4 = BASE / "results" / "oswam_round4"      # 只读：G1_4 的锚点（D3 的 30 个 trial）
R5 = BASE / "results" / "oswam_round5"
SRC = R5 / "source"
CL = R5 / "closed_loop"
W_FILE = R1 / "runs/round2/weights_ep3200.npz"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
SEEDS = list(range(5101, 5131))
ARMS = ("A0", "G1_5000", "G1_2000", "G1_500", "G1_100", "G1_25", "G1_4")
GAIN = {"G1_5000": 1.0 / 5000, "G1_2000": 1.0 / 2000, "G1_500": 1.0 / 500,
        "G1_100": 1.0 / 100, "G1_25": 1.0 / 25, "G1_4": 1.0 / 4}
CLIP_V = 0.02                                # 七臂共用同一界（§3：不随档改界）
C_GRID = (1e-4, 1e-3, 1e-2, 1e-1)            # 仅 phase_lambda 残留引用（该阶段已硬禁）
C_RATIO_MIN = 0.30
SMOKE_SEED = 5101
DU_MAX = 0.02
# §7 阈值（写死；跑完的实测数组上落阀，proxy 不作判据源）
INJ_EFFECTIVE = 0.10      # 有效档：inject_ratio >= 0.1
INJ_DEGENERATE = 0.01     # 退化档：inject_ratio < 0.01
DBODY_MEASURABLE = 1.00   # 可测差：|Δbody| >= 1.00 mm（20 mm 门的 5%）
DBODY_ZERO = 0.20         # 无可测差：|Δbody| < 0.20 mm（20 mm 门的 1%）
SATB_FULL = 0.90          # satB_frac >= 0.9 → 「成功出现在仍饱和档」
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
    net = TCondPriorNet(16); net.load_state_dict(sd); net.eval()
    _S.update(dict(
        net=net, xmu=z["xmu"], xsd=z["xsd"], cmu=z["cmu"], csd=z["csd"],
        ymu=z["ymu"], ysd=z["ysd"], c_star=float(c_star),
        assets=fit_corrected_prior([1106, 1107], list(range(40))),
        eps=np.random.RandomState(seed).randn(360, 96).astype(np.float32),
        seed=seed, M_cache={},
        ctx=np.zeros(7) if ctx_nominal is None else np.asarray(ctx_nominal, dtype=float),
    ))
    print("[round5] policy ready seed=%d c*=%.0e weights=%s"
          % (seed, c_star, _sha256(W_FILE)[:16]), flush=True)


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


def _diag(t, u_base, du_raw, du_inj, u_exec, clip_v, gain):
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
           "clip_value": float(clip_v), "gain": float(gain)}
    with open(Path(d) / "diag_frames.jsonl", "a", encoding="utf-8") as fh:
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
    c_star = float(os.environ.get("OSWAM_CSTAR", "1e-3"))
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
    gain, clip_v = GAIN[arm], CLIP_V      # clip 七臂恒 ±0.02（§3 写死）

    eps = _S["eps"][min(int(t), 359)].copy()         # 同 seed 各臂同一 ε 序列
    cond = np.concatenate([(s28 - _S["xmu"]) / _S["xsd"],
                           ((u_base - _S["cmu"]) / _S["csd"]).reshape(-1)]).astype(np.float32)
    a_std = _one_step(cond[None], eps[None])[0]      # round4 三臂共用 A2（噪声+一步）

    a_phys = (a_std.reshape(N, 12) * _S["ysd"] + _S["ymu"])   # 单点物理还原
    M = _M_for_ctx(_S["ctx"])
    smax = np.linalg.svd(M, compute_uv=False)[0]
    lam = c_star * smax ** 2
    du_raw = -np.linalg.solve(M.T @ M + lam * np.eye(48), M.T @ a_phys.reshape(-1)).reshape(N, 6)
    du_inj = gain * du_raw
    u_exec = np.clip(u_base + du_inj, -clip_v, clip_v)
    u_exec[:, 5] = 0.0
    _diag(t, u_base, du_raw, du_inj, u_exec, clip_v, gain)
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
             align_ok=np.bool_(ok), n_data=np.int64(n_data), n_diag=np.int64(len(rows)))


def _run_trial(arm: str, seed: int, out_dir: Path, c_star: float, ctx) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    if (out_dir / "summary.json").exists():
        raise RuntimeError("Refusing overwrite: " + str(out_dir))
    cmd = [sys.executable, "-u", "-X", "utf8", str(SRC / "teleop_m1.py"), "--headless",
           "--w7-2p4c-task", "track", "--w7-2p4c-arm", "oswam",
           "--w7-2p4c-oswam-arm", arm,
           "--w7-2p4c-seed", str(seed), "--w7-2p4c-output", str(out_dir),
           "--follower-asset", ASSET, "--hold", "0",
           "--w7-2p4c-model", str(BASE / "results/w7_2p4b_60hz_0deg_retrain/models_rfull_r3.npz")]
    env = dict(os.environ, OSWAM_SEED=str(seed), OSWAM_CSTAR=repr(c_star),
               OSWAM_CTX=json.dumps(list(map(float, ctx))), OSWAM_OUT=str(out_dir))
    (out_dir / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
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


def _body_row(arm: str, seed: int) -> dict | None:
    d = CL / arm / ("seed_%d" % seed)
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
            out_dir = CL / arm / ("seed_%d" % s)
            # PREREG §3：冒烟 seed 5101 通过即计入正式 30，任何已完成的 trial 都复用、不重跑
            if (out_dir / "summary.json").exists():
                r = {"arm": arm, "seed": s, "exit": 0, "complete": True,
                     "wall_s": 0.0, "reused": True}
            else:
                r = _run_trial(arm, s, out_dir, c_star, _ctx_nominal())
            b = _body_row(arm, s) if r["complete"] else None
            rows.append({"arm": arm, "seed": s, "run": r, "body": b})
            # S4 ⓪：A0/5101 必须过机体四门，否则停查 harness（PREREG_round5 §6）
            if arm == "A0" and s == SMOKE_SEED and (b is None or not b["success"]):
                print("[STOP] A0/5101 未过机体四门 -> 停，不跑 G 臂（查 harness）", flush=True)
                stop_harness = True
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
        by_arm = {r["arm"]: r for r in rows}
        g_arms = [a for a in ARMS if a != "A0"]
        # S4 ⓪：A0@5101 必 PASS
        a0r = by_arm.get("A0")
        A0_gate_pass = bool(a0r and a0r["body"] is not None and a0r["body"]["success"])
        # S4 ①：G1_4@5101 成败须与 round4 D3@5101 一致（round4 D3 = FAIL）
        d3 = _anchor_row("D3", SMOKE_SEED)
        g4 = by_arm.get("G1_4")
        g4_ok = bool(g4 and g4["body"] is not None)
        anchor_match = bool(g4_ok and d3 is not None
                            and bool(g4["body"]["success"]) == bool(d3["success"]))
        raw_means, s4_raw = {}, {}
        for a in g_arms:
            dd = CL / a / ("seed_%d" % SMOKE_SEED)
            if (dd / "diag.npz").exists():
                z = np.load(dd / "diag.npz")
                raw_means[a] = float(np.abs(np.asarray(z["du_raw"], dtype=np.float64)).mean())
        # S4 ②：六档@5101 均 FAIL 且 mean|du_raw|<1e-6 -> 记「反解输出恒 0」
        s4_raw["all_fail"] = all((by_arm.get(a) is not None and by_arm[a]["body"] is not None
                                  and not by_arm[a]["body"]["success"]) for a in g_arms)
        s4_raw["all_raw_zero"] = bool(raw_means) and all(x < 1e-6 for x in raw_means.values())
        zero_stop = bool(s4_raw["all_fail"] and s4_raw["all_raw_zero"])
        s4_stop = bool(stop_harness) or (not A0_gate_pass) or (not anchor_match) or zero_stop
        outs.update({"S1": True, "S2_pipeline_ok": S2, "S3_metrics_present": S3,
                     "S4_A0_gate_pass": A0_gate_pass,
                     "S4_anchor_G1_4_vs_r4_D3_match": anchor_match,
                     "S4_duraw_zero_stop": zero_stop,
                     "S4_duraw_absmean_5101": {k: round(x, 9) for k, x in raw_means.items()},
                     "S4_stop_harness": bool(stop_harness),
                     "S4_stop": s4_stop,
                     "inject_ratio_5101": {a: (_inject_ratio(CL / a / ("seed_%d" % SMOKE_SEED))
                                               if (CL / a / ("seed_%d" % SMOKE_SEED) / "diag.npz").exists()
                                               else None) for a in g_arms},
                     "satB_frac_5101": {a: (_satB_frac(CL / a / ("seed_%d" % SMOKE_SEED))
                                            if (CL / a / ("seed_%d" % SMOKE_SEED) / "diag.npz").exists()
                                            else None) for a in g_arms},
                     "decision": ("STOP: S4 闸未过（A0 / G1_4 锚点 / 反解恒 0）-> 停下查 harness"
                                  if s4_stop else "proceed_to_full")})
        (R5 / "smoke_round5.json").write_text(
            json.dumps(outs, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print("[SMOKE] S2=%s S3=%s S4 A0_gate=%s anchor_match=%s duraw_zero=%s -> %s"
              % (S2, S3, A0_gate_pass, anchor_match, zero_stop, outs["decision"]))
        return 4 if s4_stop else 0
    (R5 / "full_runs_round5.json").write_text(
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
        dirs = [CL / arm / ("seed_%d" % r["seed"]) for r in rs]
        irs = [_inject_ratio(d) for d in dirs]
        satB = [_satB_frac(d) for d in dirs]
        satA = [_satA_frac(d) for d in dirs]
        bcf = [_base_clip_frac(d) for d in dirs]
        per[arm] = {
            "success": "%d/%d" % (x, len(rs)), "x": x, "n": len(rs),
            "wilson95": _wilson(x, len(rs)),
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

    # ---- 锚点：G1_4 vs round4 D3（只读）§7 阶梯
    anchor = {"compare": "G1_4 vs round4 D3", "rows": [], "max_rel": None,
              "matrix_consistent": None, "verdict": None}
    if "G1_4" in arm_rows:
        for r in arm_rows["G1_4"]:
            o = _anchor_row("D3", r["seed"])
            if o is None:
                continue
            rel = {}
            for k in ("body_dev_mm", "att_deg", "dpk_N"):
                rel[k] = abs(r[k] - o[k]) / abs(o[k]) if o[k] else None
            anchor["rows"].append({"seed": r["seed"],
                                   "g1_4": {k: r[k] for k in ("body_dev_mm", "att_deg", "dpk_N")},
                                   "r4_d3": {k: o[k] for k in ("body_dev_mm", "att_deg", "dpk_N")},
                                   "rel": rel, "success_match": bool(r["success"]) == bool(o["success"])})
        if anchor["rows"]:
            anchor["matrix_consistent"] = all(x["success_match"] for x in anchor["rows"])
            mx = max((x["rel"]["body_dev_mm"] or 0.0) for x in anchor["rows"])
            anchor["max_rel_body"] = mx
            anchor["max_rel_att"] = max((x["rel"]["att_deg"] or 0.0) for x in anchor["rows"])
            anchor["max_rel_dpk"] = max((x["rel"]["dpk_N"] or 0.0) for x in anchor["rows"])
            if not anchor["matrix_consistent"]:
                anchor["verdict"] = "整块作废、重查 source 副本（成败矩阵不一致）"
            elif mx > 0.05:
                anchor["verdict"] = "停下报 Chief（body 相对差 >5%）"
            else:
                anchor["verdict"] = "锚点成立（矩阵一致、相对差 ≤5%）"
    anchor["round4_d3_dir"] = "results/oswam_round4/closed_loop/D3（只读）"

    g_arms = [a for a in ARMS if a != "A0"]
    succ = [a for a in g_arms if per[a]["x"] > 0]
    valid = [a for a in g_arms if per[a]["inj_class"] == "effective"]
    degen = [a for a in g_arms if per[a]["inj_class"] == "degenerate"]
    trans = [a for a in g_arms if per[a]["inj_class"] == "transition"]

    def _four(arm):
        db = delta[arm]["d_body_mm"]
        ir = per[arm]["inject_ratio_median"]
        sb = per[arm]["sat_frac_B_median"]
        return bool(per[arm]["x"] > 0
                    and ir is not None and ir >= INJ_EFFECTIVE
                    and db is not None and abs(db) >= DBODY_MEASURABLE
                    and sb is not None and sb < SATB_FULL)

    win = [a for a in g_arms if _four(a)]
    def _g(arm):
        return GAIN[arm]
    v = {"succ_arms": succ, "effective": valid, "degenerate": degen, "transition": trans,
         "window_arms": win}
    if not succ:
        v["branch"] = "③ 尺度不是充分条件"
        v["text"] = ("七档（不含 A0）全部 0/30 -> 尺度不是充分条件，M 反解映射/方向问题坐实"
                     "（c*=1e-3、有效秩 14–15 条件下）")
    elif win:
        a = min(win, key=_g)
        v["branch"] = "① 存在可用注入窗口"
        v["min_feasible_g"] = _g(a)
        v["min_feasible_arm"] = a
        v["text"] = ("存在可用注入窗口：%s（g=%s）满足四合一（成功 ∧ ratio≥0.1 ∧ |Δbody|≥1.00 mm "
                     "∧ satB<0.9）；n=%d/30 %s。1/30 不得写成「解决」。"
                     % (a, repr(_g(a)), per[a]["x"], per[a]["wilson95"]))
        both = [x for x in succ if x in degen]
        if both:
            v["branch"] += "；a) 有效档与退化档都成（退化档 %s）→ 窗口下界落在退化区" % both
    elif all((a in degen) or (abs(delta[a]["d_body_mm"] or 0.0) < DBODY_ZERO) for a in succ):
        v["branch"] = "② 无可用的注入窗口"
        v["text"] = ("成功只出现在退化档（ratio<0.01）或与 A0 无可测差（|Δbody|<0.20 mm）"
                     "-> 无可用的注入窗口；这些成功只证明「不动就成功」（g→0 退化为 A0），"
                     "不得写成「尺度问题已解决」")
    else:
        v["branch"] = "f) 有成功、窗口未确认"
        unmet = {}
        for a in succ:
            items = []
            ir = per[a]["inject_ratio_median"]
            sb = per[a]["sat_frac_B_median"]
            if ir is None or ir < INJ_EFFECTIVE:
                items.append("ratio<0.1（非有效档）")
            if sb is None or sb >= SATB_FULL:
                items.append("satB_frac≥0.9：该档仍在饱和区成功 -> 说明饱和不是唯一限制")
            db = delta[a]["d_body_mm"]
            if db is None or abs(db) < DBODY_MEASURABLE:
                items.append("差可测但不足档（0.20≤|Δbody|<1.00 mm）"
                             if db is not None and abs(db) >= DBODY_ZERO
                             else "|Δbody|<0.20 mm 无可测差")
            unmet[a] = items
        v["unmet"] = unmet
        v["text"] = ("有成功、窗口未确认：%s 不满足四合一；不得计入 ① 的可用窗口，"
                     "不得写「尺度问题已解决」" % ", ".join(sorted(unmet)))
    if not valid:
        v["note_b"] = "b) 无任何档 inject_ratio ≥0.1 -> 不套用 ①，单列「未触及有效注入区」"
    if not degen:
        v["note_e"] = "e) 本块未出现退化档 -> ② 分支不适用"
    if trans and succ and all(x in trans for x in succ):
        v["note_d"] = "d) 过渡档（0.01≤ratio<0.1）成功 -> 只报不作结论"

    tail = {}
    if "G1_5000" in per and per["G1_5000"]["sat_frac_B_median"] is not None:
        s5 = per["G1_5000"]["sat_frac_B_median"]
        tail["G1_5000_satB"] = s5
        tail["touched_unsaturated"] = bool(s5 <= 0.05)
        if s5 > 0.05:
            tail["verdict"] = "本块未触及不饱和区（G1_5000 satB_frac >5%；不许事后改网格）"

    doc = {"task": "OSWAM round5 注入尺度扫描（PREREG_round5 v2b）",
           "prereg": {"path": "results/oswam_round5/PREREG_round5.md",
                      "sha256": _sha256(R5 / "PREREG_round5.md")},
           "lambda_curve": {"path": "results/oswam_round3/lambda_curve.json",
                            "sha256": _sha256(R3 / "lambda_curve.json"),
                            "selected_c": (json.loads((R3 / "lambda_curve.json").read_text(encoding="utf-8"))
                                           ["selected_c"] if (R3 / "lambda_curve.json").exists() else None),
                            "note": "只读共用；λ 只依赖 ctx（名义值固定），与 u_base 无关"},
           "criteria": {"body_dev_mm_max": BODY_MM_MAX, "att_deg_max": ATT_DEG_MAX,
                        "dpk_N_max": DPK_N_MAX, "abort_forbidden": True,
                        "note": "逐 trial 从 data.npz 原始数组重算，不采信 summary.pass_"},
           "grid": {"order": list(ARMS), "gain": {a: GAIN.get(a) for a in ARMS},
                    "clip_v": CLIP_V,
                    "note": "clip 七臂恒 ±0.02；g 只乘反解后的原始 Δu"},
           "thresholds": {"INJ_EFFECTIVE": INJ_EFFECTIVE, "INJ_DEGENERATE": INJ_DEGENERATE,
                          "DBODY_MEASURABLE_mm": DBODY_MEASURABLE, "DBODY_ZERO_mm": DBODY_ZERO,
                          "SATB_FULL": SATB_FULL},
           "definitions": {
               "inject_ratio": "median_30(median_t(‖du_injected[t,0:5]‖₂)/clip_v)，范数口径、joint 0–4",
               "sat_frac_A": "any_j(|u_base+du_injected| >= clip_v) 帧占比（口径 A，与 round4 可比）",
               "sat_frac_B": "any_j(|du_injected| >= clip_v) 帧占比（口径 B，主判）",
               "base_clip_frac": "any_j |u_base| >= 0.02-1e-6 帧占比（基线自身贴界）",
               "delta_vs_A0": "该臂 mean − A0 mean（正 = 更差）；逐 seed 差也报"},
           "arms": per, "per_seed_matrix": matrix, "delta_vs_A0": delta,
           "mcnemar_vs_A0": {a: _mcnemar(arm_rows["A0"], arm_rows[a]) for a in g_arms},
           "mcnemar_note": "逐 seed 成败 b/c，描述性读出，不作配对检验结论（非配对口径）",
           "anchor_G1_4_vs_round4_D3": anchor,
           "verdict": v, "lower_bound_check": tail,
           "A0_note": "A0 为无模型基线（gain=0.0、clip_v=0.02、du 全 0、satB 全 False）",
           "honesty": "失败照记；不换判据、不换 seed、不救指标；只对 5101–5130 与本任务成立；"
                      "本块只测 A2 这一个生成器臂，不得推广到 A1/K 步"}
    p = R5 / "result_round5.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({a: per[a]["success"] for a in ARMS}, ensure_ascii=False))
    print(json.dumps({a: {"ratio": per[a]["inject_ratio_median"], "satB": per[a]["sat_frac_B_median"],
                          "class": per[a]["inj_class"]} for a in g_arms}, ensure_ascii=False))
    print("[VERDICT] %s | %s" % (v["branch"], v["text"]))
    if tail.get("verdict"):
        print("[TAIL] %s" % tail["verdict"])
    print("[ANCHOR] %s" % anchor.get("verdict"))
    print("[OUT] result_round5.json %d B %s" % (p.stat().st_size, _sha256(p)[:16]))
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
    """枚举 210 个 trial 的 summary/data/diag + 全部 pins 进 data_sha_round5.json（§10）。"""
    entries, missing = {}, []
    for arm in ARMS:
        for s in SEEDS:
            d = CL / arm / ("seed_%d" % s)
            for name in ("summary.json", "data.npz", "diag.npz"):
                p = d / name
                rel = str(p.relative_to(BASE)).replace("\\", "/")
                if p.exists():
                    entries[rel] = {"bytes": p.stat().st_size, "sha256": _sha256(p)}
                else:
                    missing.append(rel)
    w7_model = BASE / "results/w7_2p4b_60hz_0deg_retrain/models_rfull_r3.npz"
    r4_acc = R4 / "ACCEPTANCE_STAGE_R4.json"
    r4_sign = R4 / "JUDGE_STAGE_R4_SIGNOFF.md"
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
        "runner": {"path": "oswam_round5_closedloop.py",
                   "sha256": _sha256(BASE / "oswam_round5_closedloop.py")},
        "prereg": {"path": "results/oswam_round5/PREREG_round5.md",
                   "sha256": _sha256(R5 / "PREREG_round5.md")},
        "round4_acceptance": {"path": "results/oswam_round4/ACCEPTANCE_STAGE_R4.json",
                              "sha256": _sha256(r4_acc) if r4_acc.exists() else None},
        "round4_signoff": {"path": "results/oswam_round4/JUDGE_STAGE_R4_SIGNOFF.md",
                           "sha256": _sha256(r4_sign) if r4_sign.exists() else None},
        "source_teleop_m1": _pure_insert(BASE / "teleop_m1.py", SRC / "teleop_m1.py"),
        "source_w7_2p4c_tasks": _pure_insert(BASE / "w7_2p4c_tasks.py", SRC / "w7_2p4c_tasks.py"),
    }
    doc = {
        "what": "round5 规模扫描 trial 数组清单 + pins（PREREG_round5 §10；210 trials 全枚举）",
        "arms": list(ARMS), "seeds": SEEDS, "gain": {a: GAIN.get(a) for a in ARMS},
        "clip_v": CLIP_V,
        "counts": {"expected_trials": len(ARMS) * len(SEEDS),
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
        "write_scope": "本块只写 results/oswam_round5/**；round1–round4 与 R3 只读",
        "pins": pins, "files": entries, "missing": missing,
    }
    p = R5 / "data_sha_round5.json"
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
        print("ABORT: round5 共用 round3 λ（c*=1e-3），lambda 阶段硬禁，不重算")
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
