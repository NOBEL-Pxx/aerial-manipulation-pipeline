# -*- coding: utf-8 -*-
"""run_w7_2p2b_collect.py -- 2.2b 闭环语料采集 runner（协议先行，已预注册）

12 trials（seeds 5201-5212），headless，E2 同 flags。拒绝覆盖：windows.npz 已存在即报错。
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p2b_corpus"
SEEDS = [5201, 5202, 5203, 5204, 5205, 5206, 5207, 5208, 5209, 5210, 5211, 5212]


def main():
    proto = OUT / "protocol.json"
    assert proto.exists(), "protocol.json 必须先预注册"
    p = json.loads(proto.read_text(encoding="utf-8"))
    assert p["trial"]["seeds"] == SEEDS
    for seed in SEEDS:
        folder = OUT / ("seed_%d" % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "windows.npz").exists():
            raise RuntimeError("Refusing overwrite: " + str(folder))
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--w7-2p2b-collect", "--w7-2p2b-seed", str(seed),
               "--w7-2p2b-output", str(folder),
               "--follower-asset",
               "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
               "--hold", "0"]
        (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                             encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                               stderr=subprocess.STDOUT, timeout=1800)
        print(json.dumps(dict(seed=seed, exit=r.returncode,
                              complete=(folder / "windows.npz").exists())),
              flush=True)
    print("### DONE")


if __name__ == "__main__":
    main()
