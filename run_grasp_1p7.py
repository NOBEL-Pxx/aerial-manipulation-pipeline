# -*- coding: utf-8 -*-
"""run_grasp_1p7.py -- 1.7 抓取闭环 runner（协议先行，已预注册）

10 trials（seeds 4801-4810），headless，同 v1 验收口径（20 g / 30 mm、μ0.8、
±3 mm 抖动、v3 + baseline010 + compliant 1 N/侧 + 自适应滑移）。
拒绝覆盖：summary.json 已存在即报错。
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'grasp_1p7'
SEEDS = [4801, 4802, 4803, 4804, 4805, 4806, 4807, 4808, 4809, 4810]


def main():
    proto = OUT / 'protocol.json'
    assert proto.exists(), 'protocol.json 必须先预注册'
    p = json.loads(proto.read_text(encoding='utf-8'))
    assert p['trial']['seeds'] == SEEDS
    for seed in SEEDS:
        folder = OUT / ('seed_%d' % seed)
        folder.mkdir(parents=True, exist_ok=True)
        if (folder / 'summary.json').exists():
            raise RuntimeError('Refusing overwrite: ' + str(folder))
        cmd = [sys.executable, '-u', '-X', 'utf8', 'teleop_m1.py', '--headless',
               '--physical-grasp', '--grasp-1p7', '--grip-adaptive',
               '--hover-controller', 'v3',
               '--follower-asset', 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',
               '--grasp-seed', str(seed), '--grasp-jitter', '.003',
               '--grasp-output', str(folder),
               '--hold', '0']
        (folder / 'command.json').write_text(json.dumps(cmd, indent=2), encoding='utf-8')
        with (folder / 'console.log').open('w', encoding='utf-8') as log:
            r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=1800)
        print(json.dumps(dict(seed=seed, exit=r.returncode,
                              complete=(folder / 'summary.json').exists())), flush=True)


if __name__ == '__main__':
    main()
