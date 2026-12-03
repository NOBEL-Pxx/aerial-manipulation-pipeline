# -*- coding: utf-8 -*-
"""run_t5_diag_0deg.py -- ⑤ 推 · 0° 诊断 runner（protocol 先行；2 seeds；不摊批量）

与 90° 批量同命令形（run_w7_2p4c_disturbance.py），仅：任务 push、模型 rfull_r3（0°）、
资产 axis_x、seeds 5131/5132、输出 results/w7_2p4c_0deg/t5_diag/。
拒绝覆盖（summary.json 已存在即跳过该 seed，供被杀后续跑）。
不改任何 .py 任务代码。GPU 排队由外部 wrapper 负责（本脚本不自旋等待）。
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg" / "t5_diag"
SEEDS = [5131, 5132]
MODEL = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain" / "models_rfull_r3.npz"
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"


def main():
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert MODEL.exists(), "models_rfull_r3.npz 不存在"
    for seed in SEEDS:
        folder = OUT / ("seed_%d" % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "summary.json").exists():
            print(json.dumps(dict(seed=seed, skipped="summary exists")), flush=True)
            continue
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--w7-2p4c-task", "push", "--w7-2p4c-arm", "corrector",
               "--w7-2p4c-push", "--physical-grasp", "--hover-controller", "v3",
               "--w7-2p4c-seed", str(seed),
               "--grasp-seed", str(seed), "--grasp-jitter", ".003",
               "--w7-2p4c-output", str(folder),
               "--w7-2p4c-model", str(MODEL),
               "--follower-asset", ASSET, "--hold", "0"]
        (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                             encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                               stderr=subprocess.STDOUT, timeout=1800)
        ok = (folder / "summary.json").exists()
        print(json.dumps(dict(seed=seed, exit=r.returncode, complete=ok)),
              flush=True)
    print("### DONE", flush=True)


if __name__ == "__main__":
    main()
