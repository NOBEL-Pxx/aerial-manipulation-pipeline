# -*- coding: utf-8 -*-
"""run_com_ff_ablation.py -- 0.5 三兄弟消融 runner（协议先行，已预注册）

3 臂（none/manual/adaptive）× 3 seeds = 9 次 headless 运行。
同一 seed 的三臂共用同一上下文（rng 同源）。拒绝覆盖：result.json 已存在即报错。
"""
from pathlib import Path
import subprocess
import sys
import json

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'com_ff_ablation_0p5'
MODES = ['none', 'manual', 'adaptive']
SEEDS = [3606, 3607, 3608]


def main():
    proto = OUT / 'protocol.json'
    assert proto.exists(), 'protocol.json 必须先预注册'
    p = json.loads(proto.read_text(encoding='utf-8'))
    assert p['seeds'] == SEEDS and set(p['arms']) == set(MODES)
    for mode in MODES:
        for seed in SEEDS:
            folder = OUT / mode / ('seed_%d' % seed)
            folder.mkdir(parents=True, exist_ok=True)
            if (folder / 'result.json').exists():
                raise RuntimeError('Refusing overwrite: ' + str(folder))
            cmd = [sys.executable, '-u', '-X', 'utf8', 'teleop_m1.py', '--headless',
                   '--com-ff-ablation', '--com-ff-mode', mode,
                   '--physical-grasp', '--causal-calibration-only', '--tool-tracking', 'geometry_velocity',
                   '--causal-seed', str(seed), '--causal-output', str(folder),
                   '--follower-asset', 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',
                   '--hold', '0']
            (folder / 'command.json').write_text(json.dumps(cmd, indent=2), encoding='utf-8')
            with (folder / 'console.log').open('w', encoding='utf-8') as log:
                r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=900)
            print(json.dumps(dict(mode=mode, seed=seed, exit=r.returncode,
                                  complete=(folder / 'result.json').exists())), flush=True)


if __name__ == '__main__':
    main()
