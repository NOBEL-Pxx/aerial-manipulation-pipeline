# -*- coding: utf-8 -*-
"""run_health_fault_v3.py -- V3 全新测试 seed 采集（协议先行，已预注册）

- 只采 test split（3706–3711，全新物理重放）；train/validation 沿用 V2（SHA 钉住）。
- 采集命令与 V2 完全一致（激励 .1、物理柔顺校准工况、yaw_m90 资产）。
- 拒绝覆盖：输出目录必须为空/不存在。
"""
from pathlib import Path
import subprocess
import sys
import json

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results" / "health_labeled_v3"
TEST = [3706, 3707, 3708, 3709, 3710, 3711]


def main():
    proto = OUT / "protocol.json"
    assert proto.exists(), "protocol.json 必须先预注册"
    p = json.loads(proto.read_text(encoding="utf-8"))
    assert p["splits"]["test"] == TEST
    test_dir = OUT / "test"
    if test_dir.exists():
        assert not any(test_dir.iterdir()), "test 目录非空，拒绝覆盖"
    test_dir.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, "-u", "-X", "utf8", "teleop_m1.py", "--headless",
           "--health-corpus", "--health-seeds", ",".join(map(str, TEST)),
           "--health-excitation-scale", ".1",
           "--physical-grasp", "--causal-calibration-only", "--tool-tracking", "geometry_velocity",
           "--causal-output", str(test_dir),
           "--follower-asset", "assets/mounted_arl_so101_down_yaw_m90_candidate.usda",
           "--hold", "0"]
    (test_dir / "command.json").write_text(json.dumps(cmd, indent=2), encoding="utf-8")
    with (test_dir / "console.log").open("w", encoding="utf-8") as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=3600)
    complete = all((test_dir / ("seed_%d" % s) / "corpus.npz").exists() for s in TEST)
    print(json.dumps(dict(exit=r.returncode, complete=complete)), flush=True)


if __name__ == "__main__":
    main()
