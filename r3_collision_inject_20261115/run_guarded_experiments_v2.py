"""Frozen runs for the two-tier guard: corridor must be evidenced free, envelope must hold no
known obstacle, unknown voxels outside the corridor are recorded as unverified."""

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import time


ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results' / 'guarded_fallback_gui_v2_20261119'
PYTHON = Path('D:/Software/Miniconda3/envs/vla/python.exe')
CAMPUS = Path('C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd')
ASSET = ROOT / 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'

RULE = ('tier 1: every voxel the commanded segment passes through must be observed free; '
        'tier 2: no occupied voxel may lie inside the +-0.55 m envelope; '
        'unknown voxels inside the envelope but outside the corridor are recorded as unverified '
        'and do not veto the step')


def save(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
    temporary.replace(path)


def main():
    OUT.mkdir(parents=True, exist_ok=False)
    frozen = OUT / 'source'
    frozen.mkdir()
    hashes = {}
    for name in ('teleop_m1.py', 'campus_inspection.py', 'collision_probe.py',
                 'guarded_inspection.py', 'guarded_inspection_v2.py',
                 'guarded_inspection_select.py'):
        shutil.copy2(ROOT / name, frozen / name)
        hashes[name] = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
    protocol = dict(schema='guarded_fallback_v2', seed=0, timestep=1/60,
                    scenes=['visible', 'unseen', 'late12'],
                    policies=['guarded'],
                    primary=['contact frames', 'task completion', 'minimum center clearance'],
                    guard=RULE,
                    guard_rule='two_tier_v2',
                    claim='corridor evidenced free under the sampled map; envelope holds no '
                          'known obstacle; the unverified ring is not certified',
                    changes_vs_v1=['guard rule only', 'same scene, same seed, same controller'],
                    guard_wait_s=3., guard_speed_m_s=.5,
                    repetitions_per_cell=1, hashes=hashes,
                    limits=['single scene and seed', 'same map source',
                            'assumed deceleration, unverified map truth',
                            'unknown cells outside the corridor are not certified '
                            'and are not counted against the step',
                            'takeoff and terminal descent use existing controller'])
    save(OUT / 'PREREG.json', protocol)
    rows = []
    for scene in protocol['scenes']:
        for policy in protocol['policies']:
            name = f'{scene}_{policy}'
            directory = OUT / name
            directory.mkdir()
            env = {key: value for key, value in os.environ.items()
                   if not key.startswith('WM_')}
            env.update(WM_BARRIER='1', WM_C_MIN='.40', WM_M_MIN='1', WM_Z_TOL='20',
                       WM_GOAL_K='0', WM_COV_SCOPE='local', WM_STICKY='0',
                       WM_STATIC='0', WM_SEED='0', WM_EVIDENCE='1',
                       WM_BARRIER_UNSEEN='1' if scene == 'unseen' else '',
                       WM_BARRIER_LATE_M='12' if scene == 'late12' else '0',
                       WM_FAILCLOSED='0',
                       WM_GUARDED='1' if policy == 'guarded' else '0',
                       WM_GUARD_V2='1' if policy == 'guarded' else '0')
            command = [str(PYTHON), '-u', '-X', 'utf8', str(ROOT / 'teleop_m1.py'),
                       '--inspection', str(directory), '--playback-rate', '8',
                       '--hold', '0', '--follower-asset', str(ASSET), '--campus-usd', str(CAMPUS)]
            save(directory / 'config.json', dict(command=command,
                 environment={k: v for k, v in env.items() if k.startswith('WM_')}, hashes=hashes))
            save(OUT / 'progress.json', dict(active=name, completed=rows))
            print('START', name, flush=True)
            start = time.monotonic()
            with (directory / 'stdout.log').open('w', encoding='utf-8') as stdout, \
                 (directory / 'stderr.log').open('w', encoding='utf-8') as stderr:
                process = subprocess.Popen(command, cwd=ROOT, env=env, stdout=stdout, stderr=stderr)
                save(directory / 'process.json', dict(pid=process.pid))
                try:
                    code = process.wait(timeout=900)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    code = 'timeout'
            row = dict(run=name, exit_code=code, wall_s=time.monotonic()-start)
            for filename in ('summary.json', 'contact_probe.json'):
                path = directory / filename
                if path.exists():
                    row[filename] = json.loads(path.read_text(encoding='utf-8'))
            rows.append(row)
            save(OUT / 'results.json', rows)
            print('DONE', name, code, flush=True)
            if code != 0 or 'summary.json' not in row or 'contact_probe.json' not in row:
                raise RuntimeError(f'Incomplete run {name}; inspect logs before continuing')
    save(OUT / 'progress.json', dict(active=None, completed=[row['run'] for row in rows]))


if __name__ == '__main__':
    main()
