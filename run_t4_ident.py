# -*- coding: utf-8 -*-
"""run_t4_ident.py -- ④ v3 辨识仿真扫频 runner（protocol 先行；2 seeds）

命令与 t4_id protocol 修订 1 一致。拒绝覆盖（summary.json 已存在即跳过，供续跑）。
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4c_0deg" / "t4_id" / "stageB"
SEEDS = [5121, 5122]
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"


def main():
    assert (OUT.parent / "protocol.md").exists(), "protocol.md 必须先预注册"
    for seed in SEEDS:
        folder = OUT / ("seed_%d" % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "summary.json").exists():
            print(json.dumps(dict(seed=seed, skipped="summary exists")), flush=True)
            continue
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--t4-ident", "--t4-ident-seed", str(seed),
               "--t4-ident-output", str(folder),
               "--w7-2p4c-place", "--physical-grasp",
               "--grasp-close", ".85", "--grip-center-depth", ".08",
               "--grasp-output", str(folder / "grasp"),
               "--hover-controller", "v3",
               "--grasp-seed", str(seed), "--grasp-jitter", ".003",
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
