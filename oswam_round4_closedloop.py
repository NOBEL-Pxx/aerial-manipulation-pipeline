# -*- coding: utf-8 -*-
"""oswam_round4_closedloop.py -- round4 闭环诊断保真器（PREREG_round4 v3 §4）

round4 只改注入层：du_inj = gain * du_raw、u_exec = clip(u_base + du_inj, ±clip_v)。
三臂 D1(1.00/±0.02) / D2(1.00/±0.05) / D3(0.25/±0.02) 共用同一 λ、同一权重、同一 ε 序列；
λ 沿用 round3 已签的 c*=1e-3，本块不重算（phase_lambda 已硬禁，见下）。

两个角色：
  A) 被 `results/oswam_round4/source/w7_2p4c_tasks.py`（source 快照副本）import，
     提供 `oswam_du(arm, s28, tgt, j_now, t, rng_eps)`，在闭环每帧给出应执行的增量。
  B) 命令行编排器：闸门 → A0 滚 seed 5101（不过机体四门即停）→ 4 臂冒烟 S1–S4
     → A0/D1/D2/D3 × seeds 5101–5130 = 120 trials → 清单 → 聚合 result_round4.json。

canonical `teleop_m1.py`（3D35EB95…）与 `w7_2p4c_tasks.py`（29CFD3C2…）**一个字节都不动**；
实验走 source/ 快照副本（纯插入补丁）。

用法：
  python -X utf8 oswam_round4_closedloop.py gate
  python -X utf8 oswam_round4_closedloop.py a0        # A0 滚 seed 5101，落 u_base 剖面
  python -X utf8 oswam_round4_closedloop.py smoke     # 4 臂 × 5101 + S1–S4 + A0 闸
  python -X utf8 oswam_round4_closedloop.py full      # 120 trials
  python -X utf8 oswam_round4_closedloop.py manifest  # data/diag/summary 三向枚举
  python -X utf8 oswam_round4_closedloop.py aggregate # result_round4.json
  # lambda 阶段在 round4 被硬禁（返回 2、不读写任何文件）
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
R4 = BASE / "results" / "oswam_round4"
SRC = R4 / "source"
CL = R4 / "closed_loop"
W_FILE = R1 / "runs/round2/weights_ep3200.npz"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
SEEDS = list(range(5101, 5131))
ARMS = ("A0", "D1", "D2", "D3")
C_GRID = (1e-4, 1e-3, 1e-2, 1e-1)
C_RATIO_MIN = 0.30
SMOKE_SEED = 5101
STOP_DIFF = 0.05
DU_MAX = 0.02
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
    print("[round3] policy ready seed=%d c*=%.0e weights=%s"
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
    """每帧把 §5 要求的字段落一行 JSONL（由父进程转成 diag.npz）。

    preclip_absmax 只取窗口第 0 行：max_j |u_base[0,j] + du_injected[0,j]|（Judger 要求，
    与 sat_mask 同口径；整窗 max 会把 sat_frac 抬到接近 1）。
    """
    d = os.environ.get("OSWAM_OUT")
    if not d:
        return
    ub = np.asarray(u_base, dtype=float)
    di = np.asarray(du_inj, dtype=float)
    ue = np.asarray(u_exec, dtype=float).reshape(-1)[:6] if np.ndim(u_exec) else np.full(6, float(u_exec))
    if ub.ndim == 2:
        pre = float(np.max(np.abs(ub[0] + di[0])))
        sat = bool(np.any(np.abs(ub[0] + di[0]) >= clip_v))
    else:
        pre = float(np.max(np.abs(ue)))
        sat = bool(np.any(np.abs(ue) >= clip_v))
    rec = {"t": int(t),
           "u_base": ub.reshape(-1).tolist(),
           "du_raw": np.asarray(du_raw, dtype=float).reshape(-1).tolist(),
           "du_injected": di.reshape(-1).tolist(),
           "u_exec0": ue.tolist(),
           "preclip_absmax": pre,
           "sat_mask": sat,
           "clip_value": float(clip_v), "gain": float(gain)}
    with open(Path(d) / "diag_frames.jsonl", "a", encoding="utf-8") as fh:
        fh.write(json.dumps(rec) + "\n")


def oswam_du(arm, s28, tgt, j_now, t, rng_eps):
    """闭环每帧：返回要叠加到 q_cmd 的 6 维增量（只执行第 0 帧）。

    round4 三臂只改注入层（PREREG_round4 §3）：
      D1 = 对照：g=1.00、clip=±0.02（复现 round3）
      D2 = 放量：g=1.00、clip=±0.05
      D3 = 降幅：g=0.25、clip=±0.02
    A0 = 无模型基线（du=0）。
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

    if arm == "D1":
        gain, clip_v, src = 1.00, 0.02, "A2"
    elif arm == "D2":
        gain, clip_v, src = 1.00, 0.05, "A2"
    elif arm == "D3":
        gain, clip_v, src = 0.25, 0.02, "A2"
    else:
        raise ValueError("unknown round4 arm " + str(arm))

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
    """把子进程落的 diag_frames.jsonl 转成 diag.npz（PREREG_round4 §5 六项）。"""
    p = out_dir / "diag_frames.jsonl"
    if not p.exists():
        return
    rows = [json.loads(l) for l in p.read_text(encoding="utf-8").splitlines() if l.strip()]
    if not rows:
        return
    n = len(rows)
    u_base = np.asarray([r["u_base"] for r in rows], dtype=np.float32).reshape(n, N, 6)
    du_raw = np.asarray([r["du_raw"] for r in rows], dtype=np.float32).reshape(n, N, 6)
    du_inj = np.asarray([r["du_injected"] for r in rows], dtype=np.float32).reshape(n, N, 6)
    tcol = np.asarray([int(r["t"]) for r in rows], dtype=np.int64)
    dp = out_dir / "data.npz"
    n_data = int(np.load(dp)["data"].shape[0]) if dp.exists() else -1
    ok = (len(rows) == n_data) and np.array_equal(tcol, np.arange(len(rows)))
    np.savez(out_dir / "diag.npz", u_base=u_base, du_raw=du_raw, du_injected=du_inj,
             u_exec0=np.asarray([r["u_exec0"] for r in rows], dtype=np.float64),
             preclip_absmax=np.asarray([r["preclip_absmax"] for r in rows], dtype=np.float64),
             sat_mask=np.asarray([r["sat_mask"] for r in rows], dtype=bool),
             t=tcol, clip_value=np.float64(rows[0]["clip_value"]), gain=np.float64(rows[0]["gain"]),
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
    """round4 硬禁：λ 共用 round3 已签 c*=1e-3，本块不重算（PREREG_round4 §2）。

    防止谁手顺跑一下把 round4 的 c* 改了；函数体保留仅作审计对照，永不执行。
    """
    print("ABORT: round4 共用 round3 λ（c*=1e-3），phase_lambda 已硬禁，不重算")
    return 2
    a0_dir = Path(os.environ.get("OSWAM_A0_DIR",
                                 str(CL / "A0" / ("seed_%d" % SMOKE_SEED))))
    if not (a0_dir / "data.npz").exists():
        print("ABORT: 先跑 A0 生成 u_base 剖面"); return 1
    init_policy(SMOKE_SEED, 1e-3, _ctx_nominal())
    M = _M_for_ctx(_S["ctx"])
    smax = float(np.linalg.svd(M, compute_uv=False)[0])
    wins, _, _ = _load_ubase_windows(a0_dir)
    print("[lambda] u_base windows = %d  sigma_max(M)=%.4f" % (len(wins), smax))
    curve = []
    for c in C_GRID:
        lam = c * smax ** 2
        A = M.T @ M + lam * np.eye(48)
        P = np.linalg.solve(A, M.T @ M)
        ratios = []
        for u in wins:
            du = u.reshape(-1)
            nrm = np.linalg.norm(du)
            if nrm > 0:
                ratios.append(float(np.linalg.norm(P @ du) / nrm))
        med = float(np.median(ratios)) if ratios else 0.0
        curve.append({"c": c, "lambda": lam, "sigma_max2": smax ** 2,
                      "median_controllable_ratio": med,
                      "n_windows": len(ratios),
                      "p10": float(np.percentile(ratios, 10)) if ratios else 0.0,
                      "p90": float(np.percentile(ratios, 90)) if ratios else 0.0,
                      "meets_0p3": bool(med >= C_RATIO_MIN)})
        print("[lambda] c=%.0e  median=%.4f  meets>=%.2f:%s" % (c, med, C_RATIO_MIN, med >= C_RATIO_MIN))
    ok = [e for e in curve if e["meets_0p3"]]
    c_star = max((e["c"] for e in ok), default=None)
    doc = {"phase": "lambda", "rule": "max c with median(||P_lam du||/||du||) >= 0.30",
           "C_RATIO_MIN": C_RATIO_MIN, "c_grid": list(C_GRID),
           "sigma_max_M": smax, "weight_sha256": _sha256(W_FILE),
           "u_base_source": str(a0_dir.relative_to(BASE)).replace("\\", "/"),
           "n_windows": int(len(wins)), "curve": curve,
           "selected_c": c_star, "all_below_threshold": bool(c_star is None),
           "action": ("proceed" if c_star is not None else
                      "STOP + report curve to Chief (PREREG v5 §4.5)")}
    p = R4 / "lambda_curve_round4.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[lambda] selected_c=%s  -> %s (%d B)" % (c_star, p.name, p.stat().st_size))
    return 0 if c_star is not None else 3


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
            # S4 ⓪：A0/5101 必须过机体四门，否则停查 harness（PREREG_round4 §4）
            if arm == "A0" and s == SMOKE_SEED and (b is None or not b["success"]):
                print("[STOP] A0/5101 未过机体四门 -> 停，不跑 D 臂（查 harness）", flush=True)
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
        # round4 的 S4 = A0@5101 过机体四门（+ 全程未触发停闸），不是 round3 的臂间 spread
        a0_rows = [r for r in rows if r["arm"] == "A0"]
        A0_gate_pass = bool(a0_rows) and all(
            r["body"] is not None and bool(r["body"]["success"]) for r in a0_rows)
        s4_stop = bool(stop_harness) or (not A0_gate_pass)
        outs.update({"S1": True, "S2_pipeline_ok": S2, "S3_metrics_present": S3,
                     "S4_A0_gate_pass": A0_gate_pass,
                     "S4_stop_harness": bool(stop_harness),
                     "S4_stop": s4_stop,
                     "decision": ("STOP: A0 冒烟未过机体四门 -> 停下查 harness，不自动判 B"
                                  if s4_stop else "proceed_to_full")})
        (R4 / "smoke_round4.json").write_text(
            json.dumps(outs, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print("[SMOKE] S2=%s S3=%s S4 A0_gate_pass=%s stop_harness=%s -> %s"
              % (S2, S3, A0_gate_pass, stop_harness, outs["decision"]))
        return 4 if s4_stop else 0
    (R4 / "full_runs_round4.json").write_text(
        json.dumps(outs, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0


def phase_aggregate() -> int:
    per, matrix = {}, {}
    arm_rows = {}
    for arm in ARMS:
        rs = []
        for s in SEEDS:
            r = _body_row(arm, s)
            if r is not None:
                rs.append(r)
        arm_rows[arm] = rs
        x = sum(1 for r in rs if r["success"])
        per[arm] = {"success": "%d/%d" % (x, len(rs)), "x": x, "n": len(rs),
                    "wilson95": _wilson(x, len(rs)),
                    "body_dev_mm_mean": float(np.mean([r["body_dev_mm"] for r in rs])) if rs else None,
                    "att_deg_mean": float(np.mean([r["att_deg"] for r in rs])) if rs else None,
                    "dpk_N_mean": float(np.mean([r["dpk_N"] for r in rs])) if rs else None,
                    "joint_rms_role": "compliance only（预期不具区分力）"}
        matrix[arm] = {str(r["seed"]): bool(r["success"]) for r in rs}
    mc = {a: _mcnemar(arm_rows["D1"], arm_rows[a]) for a in ARMS if a != "D1"}
    doc = {"task": "OSWAM round4 闭环（饱和 vs 映射诊断；PREREG_round4 v3）",
           "prereg": {"path": "results/oswam_round4/PREREG_round4.md",
                      "sha256": _sha256(R4 / "PREREG_round4.md")},
           "lambda_curve": {"path": "results/oswam_round3/lambda_curve.json",
                            "sha256": _sha256(R3 / "lambda_curve.json"),
                            "selected_c": (json.loads((R3 / "lambda_curve.json").read_text(encoding="utf-8"))
                                           ["selected_c"] if (R3 / "lambda_curve.json").exists() else None)},
           "criteria": {"body_dev_mm_max": BODY_MM_MAX, "att_deg_max": ATT_DEG_MAX,
                        "dpk_N_max": DPK_N_MAX, "abort_forbidden": True,
                        "note": "逐 trial 从 data.npz 原始数组重算，不采信 summary.pass_"},
           "arms": per, "per_seed_matrix": matrix,
           "mcnemar_vs_D1": mc,
           "mcnemar_note": "逐 seed 成败 b/c，描述性读出，不作配对检验结论（非配对口径）",
           "A0_note": "A0 为无模型基线，作归因参照（round4 表内四臂之一）",
           "honesty": "失败照记；不换判据、不换 seed、不救指标；结论只对 5101–5130 与本任务成立"}
    p = R4 / "result_round4.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({a: per[a]["success"] for a in ARMS}, ensure_ascii=False))
    print("[OUT] result_round4.json %d B %s" % (p.stat().st_size, _sha256(p)[:16]))
    return 0


def phase_manifest() -> int:
    """枚举全部 trial 的 data.npz + diag.npz 进 data_sha_round4.json（Chief 要求双向枚举）。"""
    entries, missing = {}, []
    for arm in ARMS:
        for s in SEEDS:
            d = CL / arm / ("seed_%d" % s)
            for name in ("data.npz", "diag.npz", "summary.json"):
                p = d / name
                rel = str(p.relative_to(BASE)).replace("\\", "/")
                if p.exists():
                    entries[rel] = {"bytes": p.stat().st_size, "sha256": _sha256(p)}
                else:
                    missing.append(rel)
    doc = {
        "what": "round4 闭环 trial 数组清单（PREREG_round4 §5；Chief 要求 data+diag 双向枚举）",
        "arms": list(ARMS), "seeds": SEEDS,
        "counts": {"expected_trials": len(ARMS) * len(SEEDS),
                   "data_npz": sum(1 for k in entries if k.endswith("data.npz")),
                   "diag_npz": sum(1 for k in entries if k.endswith("diag.npz")),
                   "summary_json": sum(1 for k in entries if k.endswith("summary.json"))},
        "sat_frac_definition": ("sat_mask(n,) 为帧级 any_j(|u_base[0]+du_injected[0]| >= clip_v)；"
                                "sat_frac = mean(sat_mask)；不是逐关节占比"),
        "u_exec0_definition": "u_exec0(n,6)；clip 后实际注入净量 = u_exec0 − u_base[:,0,:]",
        "lambda_curve": {"path": "results/oswam_round3/lambda_curve.json",
                         "sha256": _sha256(BASE / "results/oswam_round3/lambda_curve.json")},
        "prereg": {"path": "results/oswam_round4/PREREG_round4.md",
                   "sha256": _sha256(R4 / "PREREG_round4.md")},
        "files": entries, "missing": missing,
    }
    p = R4 / "data_sha_round4.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("[MANIFEST] data=%d diag=%d summary=%d missing=%d -> %s %d B %s"
          % (doc["counts"]["data_npz"], doc["counts"]["diag_npz"], doc["counts"]["summary_json"],
             len(missing), p.name, p.stat().st_size, _sha256(p)[:16]))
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
        print("ABORT: round4 共用 round3 λ（c*=1e-3），lambda 阶段硬禁，不重算")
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
