# -*- coding: utf-8 -*-
"""run_w7_2p4_round_0deg.py -- 0° 单轮 DAgger：采集 8 seeds + 聚合训练

protocol：results/w7_2p4b_60hz_0deg_retrain/dagger_protocol.md
- 采集：seeds 5501+8*(k-1)..+7，修正器在环；r1/r3 用 `corrector`（噪声先验），
  r2 用 `corrector-det`（z=0 条件均值 = 主判据臂同款策略），以覆盖瞬态/恢复态；
  输出 results/w7_2p4_corr_0deg/rollout/r{k}/seed_*/windows.npz（拒绝覆盖）；
- 训练：w7_2p4_train_0deg.py，语料 = 0° 健康 5401–5408 ∪ rollout r1..rk，
  输出 results/w7_2p4b_60hz_0deg_retrain/models_rfull_r{k}.npz（拒绝覆盖）。
任何一步失败即退出非零（fail fast）。
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ASSET = "assets/mounted_arl_so101_down_axis_x_candidate.usda"
ROLL = ROOT / "results" / "w7_2p4_corr_0deg" / "rollout"
MODELS = ROOT / "results" / "w7_2p4b_60hz_0deg_retrain"
HEALTHY = "results/w7_2p2b_corpus_0deg:5401-5408"


def mode_for(k: int) -> str:
    return "corrector-det" if k == 2 else "corrector"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--round", type=int, required=True, choices=[1, 2, 3])
    ap.add_argument("--model", required=True)
    a = ap.parse_args()
    k = a.round
    model = Path(a.model)
    assert model.exists(), "model 不存在: " + str(model)
    assert (MODELS / "dagger_protocol.md").exists(), "dagger protocol 必须先落盘"

    seeds = [5501 + (k - 1) * 8 + i for i in range(8)]
    for seed in seeds:
        folder = ROLL / ("r%d" % k) / ("seed_%d" % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / "windows.npz").exists():
            raise RuntimeError("Refusing overwrite: " + str(folder))
        cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
               "--w7-2p4-collect", "--w7-2p4-collect-seed", str(seed),
               "--w7-2p4-collect-output", str(folder),
               "--w7-2p4-collect-model", str(model),
               "--w7-2p4-collect-mode", mode_for(k),
               "--follower-asset", ASSET,
               "--hold", "0"]
        (folder / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
        with (folder / "console.log").open("w", encoding="utf-8") as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                               timeout=1800)
        ok = (folder / "windows.npz").exists() and (folder / "rollout_stats.json").exists()
        print(json.dumps(dict(round=k, seed=seed, mode=mode_for(k), exit=r.returncode,
                              complete=ok)), flush=True)
        if r.returncode != 0 or not ok:
            raise RuntimeError("round %d seed %d failed" % (k, seed))

    corpora = [HEALTHY]
    for rr in range(1, k + 1):
        lo = 5501 + (rr - 1) * 8
        corpora.append("results/w7_2p4_corr_0deg/rollout/r%d:%d-%d" % (rr, lo, lo + 7))
    cmd = [sys.executable, "-X", "utf8", "w7_2p4_train_0deg.py",
           "--tag", "rfull_r%d" % k,
           "--corpora", ",".join(corpora),
           "--val", "results/w7_2p2b_corpus_0deg:5409-5410",
           "--held", "results/w7_2p2b_corpus_0deg:5411-5412",
           "--out", "results/w7_2p4b_60hz_0deg_retrain"]
    tr = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8")
    print(tr.stdout, flush=True)
    if tr.returncode != 0 or not (MODELS / ("models_rfull_r%d.npz" % k)).exists():
        print(tr.stderr, flush=True)
        raise RuntimeError("round %d train failed" % k)
    print(json.dumps(dict(round=k, train="ok",
                          models="models_rfull_r%d.npz" % k)), flush=True)
    print("### ROUND %d DONE" % k, flush=True)


if __name__ == "__main__":
    main()
