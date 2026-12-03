# -*- coding: utf-8 -*-
"""run_w7_2p4_pipeline.py -- 2.4 全管线驱动：三轮 DAgger + 最终评测（一次性后台）

协议：results/w7_2p4_corr/protocol.md（预注册冻结）。
- r1: 采集 5301-5308（r0 = 2.2b models.npz）→ 训练 models_r1
- r2: 采集 5309-5316（models_r1）→ 训练 models_r2
- r3: 采集 5317-5324（models_r2）→ 训练 models_r3
- 最终评测：run_w7_2p4_eval.py（5101-5110 + 恢复诊断 5325-5327）
任何一步失败即退出非零；进度逐行打印。
"""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "w7_2p4_corr"
R0 = ROOT / "results" / "w7_threeway_2p2b" / "models.npz"


def step(cmd, name):
    print("### STEP %s: %s" % (name, " ".join(cmd)), flush=True)
    r = subprocess.run([str(x) for x in cmd], cwd=ROOT)
    if r.returncode != 0:
        print("### STEP %s FAILED (exit %d)" % (name, r.returncode), flush=True)
        sys.exit(1)
    print("### STEP %s OK" % name, flush=True)


def main():
    assert (OUT / "protocol.md").exists(), "protocol.md 必须先预注册"
    assert R0.exists(), "r0 模型不存在"
    for k in (1, 2, 3):
        prev = str(R0) if k == 1 else str(OUT / ("models_r%d.npz" % (k - 1)))
        step([sys.executable, "-u", "-X", "utf8", "run_w7_2p4_round.py",
              "--round", str(k), "--model", prev], "round%d-collect+train" % k)
    step([sys.executable, "-u", "-X", "utf8", "run_w7_2p4_eval.py"],
         "final-eval")
    print("### PIPELINE DONE", flush=True)


if __name__ == "__main__":
    main()
