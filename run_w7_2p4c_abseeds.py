# -*- coding: utf-8 -*-
"""run_w7_2p4c_abseeds.py -- Demon-C：3 训练 seed × 30 trials/task，A/B 统计对比

- 模型：{fm: models_fm_s{0,1,2}, mse: models_mse_s{0,1,2}}（train_abseeds 产物）。
- 任务/判据：同 2.4c 冻结口径（t2 5101–5130、t6/t7/t8 5111–5140，onset 档
  wind 1.0 / payload 30 / act 0.85）。
- 输出：results/w7_2p4c_suite/abseeds/{kind}_s{k}/{task}/seed_*/（拒绝覆盖）；
  聚合 abseeds/result.json：每 (kind,task) 的 30×3 成功数与 Wilson 95% CI。
"""
import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_suite"
TASKS = [("t2", "track", None, list(range(5101, 5131))),
         ("t6", "wind", 1.0, list(range(5111, 5141))),
         ("t7", "payload", 30.0, list(range(5111, 5141))),
         ("t8", "act", 0.85, list(range(5111, 5141)))]
TRAIN_SEEDS = [0, 1, 2]


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def wilson(k, n, z=1.96):
    if n == 0:
        return None
    p = k / n
    den = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [max(0.0, centre - half), min(1.0, centre + half)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kind", required=True, choices=["fm", "mse"])
    ap.add_argument("--seeds", default="0,1,2")
    ap.add_argument("--resume", action="store_true",
                    help="skip folders that already have summary.json; move incomplete "
                         "folders aside instead of overwriting evidence")
    ap.add_argument("--retries", type=int, default=1,
                    help="retry a crashed/timed-out trial this many times (Isaac PhysX "
                         "warmup can hit a transient access violation)")
    ap.add_argument("--timeout", type=float, default=900.0,
                    help="per-trial wall-clock timeout seconds (normal trial ~25-60 s)")
    ap.add_argument("--skip-failures", action="store_true",
                    help="record a FAILED.json and continue instead of aborting the run")
    a = ap.parse_args()
    seeds = [int(x) for x in a.seeds.split(",")]
    kind_dir = OUT / "abseeds"
    kind_dir.mkdir(parents=True, exist_ok=True)
    for ts in seeds:
        model = OUT / ("models_%s_s%d.npz" % (a.kind, ts))
        assert model.exists(), "model 不存在: " + str(model)
        for task_id, task, level, eval_seeds in TASKS:
            for seed in eval_seeds:
                folder = kind_dir / ("%s_s%d" % (a.kind, ts)) / task_id \
                    / ("seed_%d" % seed)
                if (folder / "summary.json").exists():
                    if a.resume:
                        print(json.dumps(dict(kind=a.kind, train_seed=ts,
                                              task=task_id, seed=seed,
                                              skipped=True)), flush=True)
                        continue
                    raise RuntimeError("Refusing overwrite: " + str(folder))
                if a.resume and folder.exists() and any(folder.iterdir()):
                    # 中断留下的半成品：整体挪开保留证据，不就地覆盖
                    stamp = time.strftime("%Y%m%d_%H%M%S")
                    target = folder.with_name(folder.name + "__incomplete_" + stamp)
                    try:
                        folder.rename(target)
                    except OSError:
                        # 崩溃进程可能仍占着句柄；保留原目录，新开目录重跑
                        folder = target
                folder.mkdir(parents=True, exist_ok=True)
                cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py",
                       "--headless", "--w7-2p4c-task", task,
                       "--w7-2p4c-arm", "corrector",
                       "--w7-2p4c-seed", str(seed),
                       "--w7-2p4c-output", str(folder),
                       "--w7-2p4c-model", str(model),
                       "--follower-asset",
                       "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
                       "--hold", "0"]
                if level is not None:
                    cmd += ["--w7-2p4c-level", str(level)]
                ok = False
                code = None
                for attempt in range(1, a.retries + 2):
                    if attempt > 1:
                        # 崩溃/超时的半成品整体挪开，保留 command/console 证据；
                        # 若原目录被崩溃进程占着（WinError 5），保留原目录另开新目录
                        stamp = time.strftime("%Y%m%d_%H%M%S")
                        target = folder.with_name(
                            folder.name + "__attempt%d_%s" % (attempt - 1, stamp))
                        try:
                            folder.rename(target)
                        except OSError:
                            folder = folder.with_name(
                                folder.name + "__run%d_%s" % (attempt, stamp))
                        folder.mkdir(parents=True, exist_ok=True)
                        time.sleep(3.0)   # 给崩溃进程/GPU 上下文收尾时间
                    (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                                         encoding="utf-8")
                    with (folder / "console.log").open("w", encoding="utf-8") as log:
                        try:
                            r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                                               stderr=subprocess.STDOUT,
                                               timeout=a.timeout)
                            code = r.returncode
                        except subprocess.TimeoutExpired:
                            code = -9
                    ok = code == 0 and (folder / "summary.json").exists()
                    print(json.dumps(dict(kind=a.kind, train_seed=ts, task=task_id,
                                          seed=seed, attempt=attempt, exit=code,
                                          complete=ok)), flush=True)
                    if ok:
                        break
                if not ok:
                    (folder / "FAILED.json").write_text(json.dumps(dict(
                        kind=a.kind, train_seed=ts, task=task_id, seed=seed,
                        attempts=a.retries + 1, last_exit=code,
                        note="trial crashed/timed out; rerun this seed"), indent=2),
                        encoding="utf-8")
                    if a.skip_failures:
                        print(json.dumps(dict(kind=a.kind, train_seed=ts,
                                              task=task_id, seed=seed,
                                              failed=True)), flush=True)
                        continue
                    raise RuntimeError("%s s%d %s seed %d failed after %d attempt(s)"
                                       % (a.kind, ts, task_id, seed, a.retries + 1))
    result = dict(task="Demon-C: 3 training seeds x 30 trials/task (kind=%s)" %
                  a.kind, created="2026-11-07", kind=a.kind,
                  train_seeds=seeds, per_task={},
                  assets=dict(tasks_module_sha256=sha256_file(
                                  ROOT / "w7_2p4c_tasks.py"),
                              teleop_sha256=sha256_file(ROOT / "teleop_m1.py")),
                  sha_note="fm_s0 全部 120 trial 与 fm_s1 前 101 个 trial 在加入默认关闭的"
                           "手动输入层（--manual-flight，缺省不开）之前完成；其余 trial 之后完成。"
                           "additive 改动不进入任务路径，另以 abseeds_sha_check 单 trial 复现核对。")
    for task_id, task, level, eval_seeds in TASKS:
        rows = {}
        k_pass = 0
        n_all = 0
        rms_post = []
        missing = []
        for ts in seeds:
            rows[str(ts)] = {}
            for seed in eval_seeds:
                p = kind_dir / ("%s_s%d" % (a.kind, ts)) / task_id \
                    / ("seed_%d" % seed) / "summary.json"
                n_all += 1
                if not p.exists():
                    # 崩溃且重试后仍缺的 trial：按 intent-to-treat 记失败，并列明 seed
                    missing.append("%d/%d" % (ts, seed))
                    continue
                s = json.loads(p.read_text(encoding="utf-8"))
                rows[str(ts)][str(seed)] = dict(pass_=s["pass_"],
                                                joint_rms_post_rad=s["joint_rms_post_rad"])
                k_pass += int(s["pass_"])
                rms_post.append(s["joint_rms_post_rad"])
        result["per_task"][task_id] = dict(
            n=n_all, k_pass=k_pass, success="%d/%d" % (k_pass, n_all),
            success_rate=k_pass / n_all,
            wilson95=wilson(k_pass, n_all),
            mean_rms_post_rad=(sum(rms_post) / len(rms_post)) if rms_post else None,
            n_missing=len(missing), missing_seeds=missing,
            per_train_seed=rows)
    out_json = kind_dir / ("result_%s.json" % a.kind)
    out_json.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                        encoding="utf-8")
    print(json.dumps({t: dict(success=v["success"], wilson95=v["wilson95"],
                              rms=(round(v["mean_rms_post_rad"], 6)
                                   if v["mean_rms_post_rad"] is not None else None),
                              missing=v["n_missing"])
                      for t, v in result["per_task"].items()},
                     ensure_ascii=False), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
