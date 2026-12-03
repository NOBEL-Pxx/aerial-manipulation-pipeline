"""R37: one representative geometry-only closed-loop branch.

The 803 historical disagreements include 34 queries in the visible mission.
The first is seq 13, where the strict centre block sees 267 unknown cubes and
the exact capsule sees 0.  Running the complete visible mission from the same
seed and scene twice, with the same strict unknown veto and the same 0.01 m/s
minimum query speed, changes only the geometric predicate.  The centre arm
should refuse at seq 13 and stop; the exact arm should clear seq 13 and continue
to the segment-306 refusal already documented.

This is a mission-start branch, not a restored mid-flight state: the two runs
share every input until their first differing verdict, then diverge.  The
common takeoff and the first divergence are reported explicitly.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import time
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/geometry_branch_r37'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE = ROOT / 'results/guarded_fallback_gui_v2_20261119/visible_guarded/config.json'
SOURCE = ['campus_inspection.py', 'live_index.py', 'exact_geometry.py',
          'teleop_m1.py', 'collision_probe.py', 'guarded_inspection.py',
          'guarded_inspection_v2.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']
ARMS = {
    'centre': dict(name='visible_centre_late_strict_r37', exact='0',
                   role='3x3x3 block; partial before sample 450, strict unknown veto from 450'),
    'exact': dict(name='visible_exact_late_strict_r37', exact='1',
                  role='exact capsule-AABB; partial before sample 450, strict unknown veto from 450'),
}


def gpu_free():
    out = subprocess.check_output([NVIDIA, '--query-gpu=memory.used,memory.total',
                                   '--format=csv,noheader,nounits'], text=True).strip()
    used, total = [float(x.strip()) for x in out.split(',')]
    return total - used


def prepare(arm):
    spec = ARMS[arm]
    arm_dir = OUT / arm
    arm_dir.mkdir(parents=True, exist_ok=True)
    src = arm_dir / 'source'
    src.mkdir(exist_ok=True)
    for name in SOURCE:
        if (ROOT / name).exists():
            shutil.copy2(ROOT / name, src / name)
    hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
              for name in SOURCE if (ROOT / name).exists()}
    protocol = dict(
        schema='geometry_only_physical_branch_v1', arm=arm, case=spec,
        base=str(BASE.relative_to(ROOT)), seed=0, dt=1 / 60,
        common_change='WM_PROSPECTIVE_STRICT_SAMPLE=450 for both arms; partial evidence before that sample',
        changed_factor='WM_EXACT_VOLUME=%s only' % spec['exact'],
        unknown_policy='allow before sample 450; veto from sample 450 for both arms',
        expected_first_divergence=dict(case='visible_guarded', seq=13, sample=450,
                                       centre='unknown (267)', exact='certified (0)'),
        query_schedule='every 24 ticks at speed >= .05 m/s; first strict query at sample 450; earlier queries clear for both arms',
        stop='fixed-anchor brake, 15 s window, no exit on threshold',
        fixed_before_results=True, adaptation=False, source_hashes=hashes,
        note='mission-start branch; all inputs common until the first differing verdict')
    (arm_dir / 'PREREG.json').write_text(json.dumps(protocol, indent=2), encoding='utf-8')
    directory = arm_dir / spec['name']
    directory.mkdir(exist_ok=True)
    for stale in ('evidence.jsonl', 'summary.json', 'timing.json', 'flight.npy',
                  'global_frames.jsonl', 'exit.json', 'stdout.log', 'stderr.log'):
        p = directory / stale
        if p.exists():
            p.unlink()
    base = json.loads(BASE.read_text(encoding='utf-8'))
    env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
    env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
    for key in ('WM_FIXED_STOP_ANCHOR', 'WM_AUDIT_REFUSE_DISTANCE_M',
                'WM_AUDIT_REFUSE_FRAME'):
        env.pop(key, None)
    env.update(WM_STOP_MODE='brake', WM_STOP_EPS_V_M_S='.02',
               WM_STOP_EPS_P_M='.05', WM_STOP_WINDOW_S='15',
               WM_STOP_FIXED_S='15', WM_GUARD_WAIT_S='15',
               WM_PROSPECTIVE='only', WM_PROSPECTIVE_LOOKAHEAD_S='.4',
               WM_PROSPECTIVE_UNKNOWN='allow', WM_PROSPECTIVE_MIN_SPEED_M_S='.05',
               WM_PROSPECTIVE_STRICT_SAMPLE='450',
               WM_EXACT_VOLUME=spec['exact'], WM_TIME_INDEX='1')
    cmd = base['command'].copy()
    cmd[cmd.index('--inspection') + 1] = str(directory)
    (directory / 'config.json').write_text(json.dumps(
        dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
             hashes=hashes, case=spec, base=str(BASE)), indent=2), encoding='utf-8')
    return directory, cmd, env


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arm', choices=sorted(ARMS), required=True)
    ap.add_argument('--launch', action='store_true')
    args = ap.parse_args()
    directory, cmd, env = prepare(args.arm)
    print('command:', ' '.join(cmd), flush=True)
    print('env:', {k: v for k, v in env.items() if k.startswith('WM_')}, flush=True)
    if not args.launch:
        return
    while gpu_free() < 2600:
        print('WAIT resources free', gpu_free(), flush=True)
        time.sleep(20)
    print('START', ARMS[args.arm]['name'], flush=True)
    try:
        with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
                (directory / 'stderr.log').open('w', encoding='utf-8') as err:
            p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err,
                               timeout=1800)
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE', p.returncode, flush=True)
    except subprocess.TimeoutExpired:
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
        print('TIMEOUT', flush=True)


if __name__ == '__main__':
    main()
