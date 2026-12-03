# -*- coding: utf-8 -*-
"""run_w7_2p4_round.py -- 2.4 单轮 DAgger：采集 8 seeds + 聚合训练

协议：results/w7_2p4_corr/protocol.md（预注册冻结）。
用法：python run_w7_2p4_round.py --round k --model <models_r{k-1} 路径>
- 采集：seeds 5301+8*(k-1)..+7，修正器在环（噪声先验），输出
  results/w7_2p4_corr/rollout/r{k}/seed_*/windows.npz（拒绝覆盖）。
- 训练：w7_2p4_train.py --round k（聚合健康语料 + rollout 1..k），
  输出 models_r{k}.npz + meta（拒绝覆盖）。
任何一步失败即退出非零（fail fast）。
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4_corr"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--round", type=int, required=True, choices=[1, 2, 3])
    ap.add_argument("--model", required=True)
    a = ap.parse_args()
    k = a.round
    model = Path(a.model)
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert model.exists(), "model 不存在: " + str(model)
    seeds = [5301 + (k - 1) * 8 + i for i in range(8)]
    for seed in seeds:
        folder = OUT / "rollout" / ("r%d" % k) / ("seed_%d" % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "windows.npz").exists():
            raise RuntimeError("Refusing overwrite: " + str(folder))
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--w7-2p4-collect", "--w7-2p4-collect-seed", str(seed),
               "--w7-2p4-collect-output", str(folder),
               "--w7-2p4-collect-model", str(model),
               "--follower-asset",
               "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
               "--hold", "0"]
        (folder / "command.json").write_text(json.dumps(cmd, indent=2),
                                             encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log,
                               stderr=subprocess.STDOUT, timeout=1800)
        ok = (folder / "windows.npz").exists() \
            and (folder / "rollout_stats.json").exists()
        print(json.dumps(dict(round=k, seed=seed, exit=r.returncode, complete=ok)),
              flush=True)
        if r.returncode != 0 or not ok:
            raise RuntimeError("round %d seed %d failed" % (k, seed))

    tr = subprocess.run([sys.executable, "-X", "utf8", "w7_2p4_train.py",
                         "--round", str(k)], cwd=ROOT,
                        capture_output=True, text=True, encoding="utf-8")
    print(tr.stdout, flush=True)
    if tr.returncode != 0 or not (OUT / ("models_r%d.npz" % k)).exists():
        print(tr.stderr, flush=True)
        raise RuntimeError("round %d train failed" % k)
    print(json.dumps(dict(round=k, train="ok",
                          models="models_r%d.npz" % k)), flush=True)
    print("### ROUND %d DONE" % k, flush=True)


if __name__ == "__main__":
    main()
