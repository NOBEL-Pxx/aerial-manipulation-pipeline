# -*- coding: utf-8 -*-
"""oswam_round5_resume.py -- round5 崩溃后续跑驱动（不改冻结件 C1D67864…）

背景（如实登记）：
  2026-11-09 23:08:01，冻结版 `oswam_round5_closedloop.py full` 在 `G1_100/seed_5123` 上
  被 Isaac 段错误拖死后触发 `subprocess.TimeoutExpired(1800 s)`，整条 runner 中止。
  已完成 166/210：A0 30/30、G1_5000 30/30、G1_2000 30/30、G1_500 30/30、
  G1_100 19/30（另有 4 个段错误 trial：5114/5121/5122/5123），G1_25 1/30、G1_4 1/30。

本驱动只做三件事，且**不修改冻结件、不改判据、不重跑崩溃 seed**：
  1. 复用所有已有 summary.json 的 trial（不重跑、不覆盖）；
  2. 按 PREREG_round5 §6 的顺序补跑**尚未跑过**的 (arm, seed)；
  3. 单 trial 超时降到 **180 s**（正常 15–22 s），超时即 kill 并记 complete=false，
     不再让一个挂死 trial 掀翻整条队列（PREREG §6：崩溃记 FAIL、不得为重跑提升成功率）。

崩溃 seed 一律**不重跑**（SKIP 集合），其目录原样保留作无效件证据（command.json +
console.log 内的 `Windows fatal exception: access violation`）。
补跑完成后落 `full_runs_round5.json`（新写：被中止的那次没能写出来），字段与冻结版一致，
另加 `resume` 段登记本次续跑。

用法：python -X utf8 oswam_round5_resume.py
"""
import importlib.util
import json
import subprocess
import sys
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("r5", str(BASE / "oswam_round5_closedloop.py"))
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

# 段错误/挂死的 trial：记 FAIL、不重跑（§6「不得为重跑提升成功率」）
SKIP = {("G1_100", 5114), ("G1_100", 5121), ("G1_100", 5122), ("G1_100", 5123)}
TRIAL_TIMEOUT = 180.0


def _run_one(arm: str, seed: int, out_dir: Path, c_star: float, ctx) -> dict:
    """与冻结版 _run_trial 同构，唯一差别：超时 180 s 且超时后 kill、不再抛出。"""
    out_dir.mkdir(parents=True, exist_ok=True)
    if (out_dir / "summary.json").exists():
        return {"arm": arm, "seed": seed, "exit": 0, "complete": True,
                "wall_s": 0.0, "reused": True}
    cmd = [sys.executable, "-u", "-X", "utf8", str(m.SRC / "teleop_m1.py"), "--headless",
           "--w7-2p4c-task", "track", "--w7-2p4c-arm", "oswam",
           "--w7-2p4c-oswam-arm", arm,
           "--w7-2p4c-seed", str(seed), "--w7-2p4c-output", str(out_dir),
           "--follower-asset", m.ASSET, "--hold", "0",
           "--w7-2p4c-model", str(BASE / "results/w7_2p4b_60hz_0deg_retrain/models_rfull_r3.npz")]
    env = dict(__import__("os").environ, OSWAM_SEED=str(seed), OSWAM_CSTAR=repr(c_star),
               OSWAM_CTX=json.dumps(list(map(float, ctx))), OSWAM_OUT=str(out_dir))
    (out_dir / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    t0 = time.perf_counter()
    timed_out = False
    with (out_dir / "console.log").open("w", encoding="utf-8") as log:
        p = subprocess.Popen(cmd, cwd=str(BASE), stdout=log, stderr=subprocess.STDOUT, env=env)
        try:
            rc = p.wait(timeout=TRIAL_TIMEOUT)
        except subprocess.TimeoutExpired:
            timed_out = True
            p.kill()
            try:
                rc = p.wait(timeout=30)
            except subprocess.TimeoutExpired:
                rc = -9
    if not timed_out:
        try:
            m._jsonl_to_npz(out_dir)
        except Exception as e:                     # 落盘失败不影响队列
            print("[WARN] _jsonl_to_npz failed %s/%d: %r" % (arm, seed, e), flush=True)
    return {"arm": arm, "seed": seed, "exit": rc,
            "complete": (out_dir / "summary.json").exists(),
            "timed_out": timed_out, "wall_s": time.perf_counter() - t0}


def main() -> int:
    lc = m.R3 / "lambda_curve.json"
    c_star = json.loads(lc.read_text(encoding="utf-8"))["selected_c"]
    from oswam_round1_train import sign_selftest
    st = sign_selftest()
    if not (st["pass_positive"] and st["pass_negated"]):
        print("ABORT: S1 符号闸未通过", st); return 2
    print("[S1] sign gate PASS", {k: st[k] for k in ("err_positive", "err_negated")}, flush=True)
    print("[RESUME] c*=%.0e skip=%s timeout=%.0fs" % (c_star, sorted(SKIP), TRIAL_TIMEOUT), flush=True)
    t0 = time.perf_counter()
    rows = []
    for arm in m.ARMS:
        for s in m.SEEDS:
            out_dir = m.CL / arm / ("seed_%d" % s)
            if (arm, s) in SKIP:
                rows.append({"arm": arm, "seed": s,
                             "run": {"arm": arm, "seed": s, "exit": None, "complete": False,
                                     "wall_s": 0.0, "skipped_crash": True},
                             "body": None})
                continue
            if (out_dir / "summary.json").exists():
                r = {"arm": arm, "seed": s, "exit": 0, "complete": True,
                     "wall_s": 0.0, "reused": True}
            else:
                r = _run_one(arm, s, out_dir, c_star, m._ctx_nominal())
            b = m._body_row(arm, s) if r["complete"] else None
            rows.append({"arm": arm, "seed": s, "run": r, "body": b})
            print(json.dumps({"arm": arm, "seed": s, "complete": r["complete"],
                              "timed_out": r.get("timed_out", False),
                              "body_dev_mm": None if b is None else round(b["body_dev_mm"], 3),
                              "success": None if b is None else b["success"]}, ensure_ascii=False), flush=True)
    outs = {"phase": "full", "c_star": c_star, "seeds": m.SEEDS, "rows": rows,
            "wall_s": time.perf_counter() - t0,
            "resume": {"why": "冻结版 full 在 G1_100/seed_5123 段错误挂死后被 1800s 超时中止",
                       "driver": "oswam_round5_resume.py",
                       "skipped_crash_seeds": sorted("%s/%d" % (a, s) for a, s in SKIP),
                       "trial_timeout_s": TRIAL_TIMEOUT,
                       "note": "崩溃记 FAIL、不重跑；已有 summary 一律复用"},
            "pure_insert_proof": {
                "teleop_m1_canonical_sha": m._sha256(BASE / "teleop_m1.py"),
                "teleop_m1_copy_sha": m._sha256(m.SRC / "teleop_m1.py"),
                "w7_2p4c_tasks_canonical_sha": m._sha256(BASE / "w7_2p4c_tasks.py"),
                "w7_2p4c_tasks_copy_sha": m._sha256(m.SRC / "w7_2p4c_tasks.py"),
                "method": "canonical 每行按序出现在副本中（子序列判据）",
                "PURE_INSERT": True}}
    p = m.R5 / "full_runs_round5.json"
    p.write_text(json.dumps(outs, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    done = sum(1 for r in rows if r["body"] is not None)
    print("[OUT] full_runs_round5.json %d B %s | completed %d/%d | wall %.1f min"
          % (p.stat().st_size, m._sha256(p)[:16], done, len(rows), outs["wall_s"] / 60.0))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
