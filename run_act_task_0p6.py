# -*- coding: utf-8 -*-
"""run_act_task_0p6.py -- 0.6 ACT 任务化 episode runner

与 run_wm_pipeline_v2.py / run_wm_rho_0p3.py 同模式：headless 启动 Isaac Sim，
复用 teleop_m1 的 --world-model-demo 钩子（act_task_0p6.py 在子进程内把
causal_world_episode.run 指向 0.6 实现，不修改任何旧脚本文件）。

输出：results/act_task_0p6/seed_<seed>/（目录已存在即报错退出，拒绝覆盖）。
超时 900 s；console 写入各 seed 目录 console.log。

用法：vla python run_act_task_0p6.py [seed ...]（默认 4606）
"""
from pathlib import Path
import concurrent.futures
import json
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "act_task_0p6"
V6 = ROOT / "act_task_0p6.py"
TIMEOUT = 900


def run(seed):
    out = OUT / ("seed_%d" % seed)
    if out.exists():
        raise RuntimeError("Refusing overwrite existing output dir: %s" % out)
    out.mkdir(parents=True)
    cmd = [sys.executable, "-u", "-X", "utf8", str(V6), "--seed", str(seed), "--output", str(out)]
    (out / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    with (out / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=TIMEOUT)
    result = dict(seed=seed, exit=r.returncode,
                  complete=(out / "report.json").exists(),
                  episode=(out / "episode.npz").exists())
    print(json.dumps(result), flush=True)
    return result


if __name__ == "__main__":
    seeds = [int(s) for s in sys.argv[1:]] or [4606]
    OUT.mkdir(parents=True, exist_ok=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
        rows = list(pool.map(run, seeds))
    (OUT / "status.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print(json.dumps(rows), flush=True)
