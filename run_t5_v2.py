# -*- coding: utf-8 -*-
"""run_t5_v2.py -- ⑤ 推 二版控制律 runner（protocol 先行；先单 seed 5131）

命令与 results/w7_2p4c_0deg/t5_v2/protocol.md §2 一致。拒绝覆盖（summary 已存在即跳过）。
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg" / "t5_v2"
SEEDS = [5131]
MODEL = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain" / "models_rfull_r3.npz"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"


def main():
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    for seed in SEEDS:
        folder = OUT / ("seed_%d" % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "summary.json").exists():
            print(json.dumps(dict(seed=seed, skipped="summary exists")), flush=True)
            continue
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--t5-v2", "--t5-v2-output", str(folder),
               "--w7-2p4c-push", "--physical-grasp", "--hover-controller", "v3",
               "--w7-2p4c-seed", str(seed),
               "--grasp-seed", str(seed), "--grasp-jitter", ".003",
               "--w7-2p4c-model", str(MODEL),
               "--follower-asset", ASSET, "--hold", "0"]
        (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                             encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                               stderr=subprocess.STDOUT, timeout=2400)
        ok = (folder / "summary.json").exists()
        print(json.dumps(dict(seed=seed, exit=r.returncode, complete=ok)), flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
