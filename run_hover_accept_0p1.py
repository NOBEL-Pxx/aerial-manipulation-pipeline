# -*- coding: utf-8 -*-
"""run_hover_accept_0p1.py -- 0.1 双配置悬停正式验收 runner（协议先行，已预注册）

- yaw90_baseline010（正式控制栈）与 unsat_yaw010（诊断体制，不设默认）各 3 seeds。
- 门槛：scale≥0.95、|wz|<0.02 rad/s、δpk<3N（protocol.json 预注册）。
- 拒绝覆盖：每 seed 目录 static.json 已存在即报错。
"""
from pathlib import Path
import subprocess
import sys
import json

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'hover_accept_0p1'
CONFIGS = [
    dict(name='yaw90_baseline010', thrust_model='baseline010', seeds=[3406, 3407, 3408]),
    dict(name='unsat_yaw010', thrust_model='unsat_yaw010', seeds=[3506, 3507, 3508]),
]


def main():
    proto = OUT / 'protocol.json'
    assert proto.exists(), 'protocol.json 必须先预注册'
    p = json.loads(proto.read_text(encoding='utf-8'))
    for cfg in CONFIGS:
        assert p['configs'][cfg['name']]['seeds'] == cfg['seeds']
    for cfg in CONFIGS:
        for seed in cfg['seeds']:
            folder = OUT / cfg['name'] / ('seed_%d' % seed)
            folder.mkdir(parents=True, exist_ok=True)
            if (folder / 'static.json').exists():
                raise RuntimeError('Refusing overwrite: ' + str(folder))
            cmd = [sys.executable, '-u', '-X', 'utf8', 'teleop_m1.py', '--headless',
                   '--static-acceptance-multi', '--thrust-model', cfg['thrust_model'],
                   '--physical-grasp', '--causal-calibration-only', '--tool-tracking', 'geometry_velocity',
                   '--causal-seed', str(seed), '--causal-output', str(folder),
                   '--follower-asset', 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',
                   '--hold', '0']
            (folder / 'command.json').write_text(json.dumps(cmd, indent=2), encoding='utf-8')
            with (folder / 'console.log').open('w', encoding='utf-8') as log:
                r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=600)
            print(json.dumps(dict(config=cfg['name'], seed=seed, exit=r.returncode,
                                  complete=(folder / 'static.json').exists())), flush=True)


if __name__ == '__main__':
    main()
