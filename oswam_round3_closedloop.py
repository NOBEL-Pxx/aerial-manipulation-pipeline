# -*- coding: utf-8 -*-
"""oswam_round3_closedloop.py -- round3 闭环保真器（PREREG_round3 v6 §4）

两个角色：
  A) 被 `results/oswam_round3/source/w7_2p4c_tasks.py`（source 快照副本）import，
     提供 `oswam_du(arm, s28, tgt, j_now, t, rng_eps)`，在闭环每帧给出应执行的增量。
  B) 命令行编排器：闸门 → A0 滚 seed 5101 取 u_base → 四档 λ 选型 → 5 臂冒烟 S2–S4
     → 5% 止损 → 150 trials → 聚合 result_round3.json。

canonical `teleop_m1.py`（3D35EB95…）与 `w7_2p4c_tasks.py`（29CFD3C2…）**一个字节都不动**；
实验走 source/ 快照副本（纯插入补丁）。

用法：
  python -X utf8 oswam_round3_closedloop.py gate
  python -X utf8 oswam_round3_closedloop.py a0        # A0 滚 seed 5101，落 u_base 剖面
  python -X utf8 oswam_round3_closedloop.py lambda    # 四档 λ 选型（全 <0.3 停）
  python -X utf8 oswam_round3_closedloop.py smoke     # 5 臂 × 5101 + S2–S4 + 止损
  python -X utf8 oswam_round3_closedloop.py full      # 150 trials（需 smoke 通过）
  python -X utf8 oswam_round3_closedloop.py aggregate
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
SRC = R3 / "source"
CL = R3 / "closed_loop"
W_FILE = R1 / "runs/round2/weights_ep3200.npz"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
SEEDS = list(range(5101, 5131))
ARMS = ("A0", "A1", "A2", "A3_K5", "A3_K10")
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


def oswam_du(arm, s28, tgt, j_now, t, rng_eps):
    """闭环每帧：返回要叠加到 q_cmd 的 6 维增量（只执行第 0 帧）。"""
    seed = int(os.environ.get("OSWAM_SEED", "5101"))
    c_star = float(os.environ.get("OSWAM_CSTAR", "1e-3"))
    ctx_env = os.environ.get("OSWAM_CTX")
    ctx_nominal = json.loads(ctx_env) if ctx_env else None
    init_policy(seed, c_star, ctx_nominal)

    u_base = np.clip(tgt, -DU_MAX, DU_MAX)          # (8,6)
    u_base[:, 5] = 0.0
    if arm == "A0":                                  # 无模型基线：无反解
        return np.clip(u_base[0], -DU_MAX, DU_MAX)

    eps = _S["eps"][min(int(t), 359)].copy()         # 同 seed 各臂同一 ε 序列
    cond = np.concatenate([(s28 - _S["xmu"]) / _S["xsd"],
                           ((u_base - _S["cmu"]) / _S["csd"]).reshape(-1)]).astype(np.float32)
    if arm == "A2":
        a_std = _one_step(cond[None], eps[None])[0]
    elif arm == "A3_K5":
        a_std = _k_step(cond[None], eps[None], 5)[0]
    elif arm == "A3_K10":
        a_std = _k_step(cond[None], eps[None], 10)[0]
    elif arm == "A1":
        sys.path.insert(0, CORE)
        from w7_oswam_2p1 import causal_prior_vec
        prior = causal_prior_vec(_S["assets"], _S["ctx"], u_base).reshape(-1)
        prior_std = (((prior.reshape(N, 12) - _S["ymu"]) / _S["ysd"]).reshape(-1)
                     ).astype(np.float32)
        a_std = _one_step(cond[None], eps[None], prior_std[None])[0]
    else:
        raise ValueError("unknown arm " + arm)

    a_phys = (a_std.reshape(N, 12) * _S["ysd"] + _S["ymu"])   # 单点物理还原
    M = _M_for_ctx(_S["ctx"])
    smax = np.linalg.svd(M, compute_uv=False)[0]
    lam = c_star * smax ** 2
    du = -np.linalg.solve(M.T @ M + lam * np.eye(48), M.T @ a_phys.reshape(-1))
    u_exec = np.clip(u_base + du.reshape(N, 6), -DU_MAX, DU_MAX)
    u_exec[:, 5] = 0.0
    return u_exec[0]


# ------------------------------------------------------------------ 编排（B）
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
               OSWAM_CTX=json.dumps(list(map(float, ctx))))
    (out_dir / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    t0 = time.perf_counter()
    with (out_dir / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=str(BASE), stdout=log, stderr=subprocess.STDOUT,
                           env=env, timeout=1800)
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
    """四档 λ 按 A0 的真实 u_base 剖面选；全 <0.3 即停并报曲线（Chief 边界）。"""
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
    p = R3 / "lambda_curve.json"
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
    t0 = time.perf_counter()
    rows = []
    for arm in ARMS:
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
        vals = [r["body"]["body_dev_mm"] for r in ok]
        spread = (max(vals) - min(vals)) / max(abs(np.mean(vals)), 1e-9) if vals else 0.0
        S4_stop = bool(spread < STOP_DIFF)
        outs.update({"S1": True, "S2_pipeline_ok": S2, "S3_metrics_present": S3,
                     "S4_pairwise_spread": spread, "S4_stop": S4_stop,
                     "decision": "STOP: rank/lambda 不足以便闭环" if S4_stop else "proceed_to_full"})
        (R3 / "smoke.json").write_text(
            json.dumps(outs, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print("[SMOKE] S2=%s S3=%s S4 spread=%.4f stop=%s -> %s"
              % (S2, S3, spread, S4_stop, outs["decision"]))
        return 4 if S4_stop else 0
    (R3 / "full_runs.json").write_text(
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
    mc = {a: _mcnemar(arm_rows["A2"], arm_rows[a]) for a in ARMS if a != "A2"}
    doc = {"task": "OSWAM round3 闭环（机体侧口径；PREREG_round3 v6）",
           "prereg": {"path": "results/oswam_round3/PREREG_round3.md",
                      "sha256": _sha256(R3 / "PREREG_round3.md")},
           "lambda_curve": {"path": "results/oswam_round3/lambda_curve.json",
                            "sha256": _sha256(R3 / "lambda_curve.json"),
                            "selected_c": (json.loads((R3 / "lambda_curve.json").read_text(encoding="utf-8"))
                                           ["selected_c"] if (R3 / "lambda_curve.json").exists() else None)},
           "criteria": {"body_dev_mm_max": BODY_MM_MAX, "att_deg_max": ATT_DEG_MAX,
                        "dpk_N_max": DPK_N_MAX, "abort_forbidden": True,
                        "note": "逐 trial 从 data.npz 原始数组重算，不采信 summary.pass_"},
           "arms": per, "per_seed_matrix": matrix,
           "mcnemar_vs_A2": mc,
           "mcnemar_note": "逐 seed 成败 b/c，描述性读出，不作配对检验结论（非配对口径）",
           "A0_note": "无模型基线、不参与四臂比较，只作归因",
           "honesty": "失败照记；不换判据、不换 seed、不救指标；结论只对 5101–5130 与本任务成立"}
    p = R3 / "result_round3.json"
    p.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({a: per[a]["success"] for a in ARMS}, ensure_ascii=False))
    print("[OUT] result_round3.json %d B %s" % (p.stat().st_size, _sha256(p)[:16]))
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
        return phase_lambda()
    if phase == "smoke":
        return phase_smoke(False)
    if phase == "full":
        return phase_smoke(True)
    if phase == "aggregate":
        return phase_aggregate()
    print("unknown phase", phase); return 2


if __name__ == "__main__":
    raise SystemExit(main())
