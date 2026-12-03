# -*- coding: utf-8 -*-
"""run_w7_heldout.py -- W7 留出 seed 采集（3906-3911，标准 causal-e1 协议，yaw90 资产）"""
from pathlib import Path
import subprocess
import sys
import json
import concurrent.futures

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_heldout"
SEEDS = [3906, 3907, 3908, 3909, 3910, 3911]


def run(seed):
    p = OUT / ("seed_%d" % seed)
    p.mkdir(parents=True, exist_ok=True)
    if (p / "corpus.npz").exists() or (p / "long_steps.npz").exists():
        return dict(seed=seed, skipped=True)
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--causal-e1", "--causal-configs", "50", "--causal-signed",
           "--causal-long-horizon", "60", "--causal-trajectory-test",
           "--causal-seed", str(seed), "--causal-dose", "0.05",
           "--follower-asset", "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
           "--causal-output", str(p), "--hold", "0"]
    (p / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    with (p / "collection.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=1800)
    complete = (p / "long_steps.npz").exists() and (p / "q_corpus.pt").exists()
    print(json.dumps(dict(seed=seed, exit=r.returncode, complete=complete)), flush=True)
    return dict(seed=seed, exit=r.returncode, complete=complete)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "protocol.json").write_text(json.dumps(
        dict(seeds=SEEDS, task="W7 held-out: standard causal-e1 protocol (dose 0.05, yaw90 asset)",
             note="frozen eval for the three-prior one-step action generation comparison"), indent=2),
        encoding="utf-8")
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        rows = list(pool.map(run, SEEDS))
    (OUT / "status.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print(json.dumps(rows), flush=True)
