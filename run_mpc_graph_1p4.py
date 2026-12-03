# -*- coding: utf-8 -*-
"""run_mpc_graph_1p4.py -- 1.4 图信息 MPC runner（协议先行，已预注册）

3 臂（baseline/mpc_g/mpc_g_refit）× 3 seeds（4706/4707/4708），headless；
拒绝覆盖：result.json 已存在即报错。
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'mpc_graph_1p4'
ARMS = ['baseline', 'g', 'refit']
SEEDS = [4706, 4707, 4708]


def main():
    proto = OUT / 'protocol.json'
    assert proto.exists(), 'protocol.json 必须先预注册'
    p = json.loads(proto.read_text(encoding='utf-8'))
    assert p['seeds'] == SEEDS
    for arm in ARMS:
        for seed in SEEDS:
            folder = OUT / arm / ('seed_%d' % seed)
            folder.mkdir(parents=True, exist_ok=True)
            if (folder / 'result.json').exists():
                raise RuntimeError('Refusing overwrite: ' + str(folder))
            cmd = [sys.executable, '-u', '-X', 'utf8', 'teleop_m1.py', '--headless',
                   '--mpc-accept', '--mpc-arm', arm,
                   '--physical-grasp', '--causal-calibration-only', '--tool-tracking', 'geometry_velocity',
                   '--causal-seed', str(seed), '--causal-output', str(folder),
                   '--follower-asset', 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',
                   '--hold', '0']
            (folder / 'command.json').write_text(json.dumps(cmd, indent=2), encoding='utf-8')
            with (folder / 'console.log').open('w', encoding='utf-8') as log:
                r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=900)
            print(json.dumps(dict(arm=arm, seed=seed, exit=r.returncode,
                                  complete=(folder / 'result.json').exists())), flush=True)


if __name__ == '__main__':
    main()
