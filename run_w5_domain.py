# -*- coding: utf-8 -*-
"""run_w5_domain.py -- 0.4 W5 域随机化语料 runner（协议先行，已预注册）

顺序：先风阻力标定（4101/4102），再 8 块语料 × 2 seeds（4201/4202），
每块 20 位形、E1 同协议（8 步短窗 + 60 步长窗、±dose、签名干预）。
拒绝覆盖：目标文件已存在即报错。
"""
from pathlib import Path
import subprocess
import sys
import json

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results' / 'w5_domain_0p4'
CAL_SEEDS = [4101, 4102]
CORPUS_SEEDS = [4201, 4202]


def base_cmd(extra):
    return [sys.executable, '-u', '-X', 'utf8', 'teleop_m1.py', '--headless',
            '--physical-grasp', '--causal-calibration-only', '--tool-tracking', 'geometry_velocity',
            '--causal-dose', '0.05', '--causal-signed', '--causal-long-horizon', '60',
            '--follower-asset', 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda',
            '--hold', '0'] + extra


def run_one(label, folder, cmd):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'command.json').write_text(json.dumps(cmd, indent=2), encoding='utf-8')
    with (folder / 'console.log').open('w', encoding='utf-8') as log:
        r = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=3600)
    print(json.dumps(dict(block=label, exit=r.returncode)), flush=True)
    return r.returncode


def main():
    proto = OUT / 'protocol.json'
    assert proto.exists(), 'protocol.json 必须先预注册'
    p = json.loads(proto.read_text(encoding='utf-8'))
    blocks = p['blocks']

    # 1) 风阻力标定（必须先于风块）
    for seed in CAL_SEEDS:
        folder = OUT / 'wind_calibration' / ('seed_%d' % seed)
        if (folder / 'calibration.json').exists():
            raise RuntimeError('Refusing overwrite: ' + str(folder))
        cmd = base_cmd(['--w5-wind-calibration', '--causal-seed', str(seed),
                        '--causal-output', str(folder)])
        run_one('calibration_%d' % seed, folder, cmd)
        assert (folder / 'calibration.json').exists(), 'wind calibration failed: ' + str(folder)

    # 2) 8 块语料
    for name, spec in blocks.items():
        for seed in CORPUS_SEEDS:
            folder = OUT / name / ('seed_%d' % seed)
            if (folder / 'q_corpus.pt').exists():
                raise RuntimeError('Refusing overwrite: ' + str(folder))
            cmd = base_cmd(['--w5-domain', '--causal-configs', '20',
                            '--w5-payload-g', str(spec['payload_g']),
                            '--w5-actuator-gain', str(spec['actuator_gain']),
                            '--w5-wind-mps', str(spec['wind_mps']),
                            '--causal-seed', str(seed), '--causal-output', str(folder)])
            run_one(name + '_%d' % seed, folder, cmd)
    print(json.dumps(dict(status='all done')), flush=True)


if __name__ == '__main__':
    main()
