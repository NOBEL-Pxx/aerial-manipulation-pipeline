# -*- coding: utf-8 -*-
"""run_w7_2p2b_collect_0deg.py -- 0° 闭环跟踪语料采集 runner（protocol 先行）

与 run_w7_2p2b_collect.py 逐字同配方，仅差异：0° 资产（B2E29F74）+ seeds 5401-5412
+ 输出目录 results/w7_2p2b_corpus_0deg/。拒绝覆盖：windows.npz 已存在即报错。
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p2b_corpus_0deg"
SEEDS = [5401, 5402, 5403, 5404, 5405, 5406, 5407, 5408, 5409, 5410, 5411, 5412]
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"


def check_windows(folder):
    p = folder / "windows.npz"
    if not p.exists():
        return None
    z = np.load(p)
    ok = (z["X0"].shape[1:] == (28,) and z["Tgt"].shape[1:] == (8, 6)
          and z["Ud"].shape[1:] == (8, 6))
    return dict(n_windows=int(z["X0"].shape[0]), schema_ok=bool(ok),
                shapes={k: list(z[k].shape) for k in ("X0", "Tgt", "Ud")})


def main():
    proto = OUT / "protocol.md"
    assert proto.exists(), "protocol.md 必须先预注册"
    rows = []
    for seed in SEEDS:
        folder = OUT / ("seed_%d" % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "windows.npz").exists():
            raise RuntimeError("Refusing overwrite: " + str(folder))
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--w7-2p2b-collect", "--w7-2p2b-seed", str(seed),
               "--w7-2p2b-output", str(folder),
               "--follower-asset", ASSET, "--hold", "0"]
        (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                             encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                               stderr=subprocess.STDOUT, timeout=1800)
        chk = check_windows(folder)
        row = dict(seed=seed, exit=r.returncode, windows=chk)
        rows.append(row)
        print(json.dumps(row), flush=True)
        if r.returncode != 0 or chk is None or not chk["schema_ok"]:
            print("### seed %d FAILED, continuing to next seed" % seed, flush=True)
    (OUT / "collection.json").write_text(json.dumps(rows, indent=2),
                                         encoding="utf-8")
    n_ok = sum(1 for x in rows if x["exit"] == 0 and x["windows"]
               and x["windows"]["schema_ok"])
    print("### DONE ok=%d/%d" % (n_ok, len(SEEDS)))


if __name__ == "__main__":
    main()
