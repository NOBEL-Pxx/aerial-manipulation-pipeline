"""Real Fallback from the state actually reached 0.4 s after the refusal.

The exact-partial arm is deterministic at seed 0.  It is replayed with a
frame-indexed stop fixture at sample 329, which is the state 24 ticks after
sample 305.  No map verdict causes the refusal; the fixture overrides them at
that sample, exactly as the earlier state-reflight protocol does.  The 15 s
fixed-anchor brake then runs in physics, and its sweep is audited against the
map frozen at sample 329.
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
OUT = ROOT / 'results/future_fallback_r37'
BASE = ROOT / 'results/policy_matrix_r36/exact/visible_exact_partial_w15_r36/config.json'
NAME = 'visible_future_fallback_w15'
FRAME = 329
SOURCE = ['campus_inspection.py', 'live_index.py', 'exact_geometry.py',
          'teleop_m1.py', 'collision_probe.py', 'guarded_inspection.py',
          'guarded_inspection_v2.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'


def gpu_free():
    out = subprocess.check_output([NVIDIA, '--query-gpu=memory.used,memory.total',
                                   '--format=csv,noheader,nounits'], text=True).strip()
    used, total = [float(x.strip()) for x in out.split(',')]
    return total - used


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--launch', action='store_true')
    args = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    src = OUT / 'source'
    src.mkdir(exist_ok=True)
    for name in SOURCE:
        if (ROOT / name).exists():
            shutil.copy2(ROOT / name, src / name)
    hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
              for name in SOURCE if (ROOT / name).exists()}
    (OUT / 'PREREG.json').write_text(json.dumps(dict(
        schema='future_state_fallback_v1', case=NAME, base=str(BASE), seed=0, dt=1 / 60,
        trigger='WM_AUDIT_REFUSE_FRAME=%d, sample 24 ticks after the r36 refusal sample 305' % FRAME,
        source_run='results/policy_matrix_r36/exact/visible_exact_partial_w15_r36',
        expected_pose='flight.npy[329] of the source run; reproduction tolerance 20 mm and 10 mm/s',
        stop='fixed-anchor brake, 15 s window, no exit rule',
        audit_map='known_free_voxels.json and occupied_voxels.json frozen at the trigger',
        source_hashes=hashes, fixed_before_results=True), indent=2), encoding='utf-8')
    directory = OUT / NAME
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
                'WM_AUDIT_REFUSE_FRAME', 'WM_PROSPECTIVE'):
        env.pop(key, None)
    env.update(WM_STOP_MODE='brake', WM_STOP_EPS_V_M_S='.02',
               WM_STOP_EPS_P_M='.05', WM_STOP_WINDOW_S='15',
               WM_STOP_FIXED_S='15', WM_GUARD_WAIT_S='15',
               WM_AUDIT_REFUSE_FRAME=str(FRAME))
    cmd = base['command'].copy()
    cmd[cmd.index('--inspection') + 1] = str(directory)
    (directory / 'config.json').write_text(json.dumps(
        dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
             hashes=hashes, case=dict(name=NAME, frame=FRAME)), indent=2), encoding='utf-8')
    print('command:', ' '.join(cmd), flush=True)
    print('env:', {k: v for k, v in env.items() if k.startswith('WM_')}, flush=True)
    if not args.launch:
        return
    while gpu_free() < 2600:
        print('WAIT resources', gpu_free(), flush=True)
        time.sleep(20)
    try:
        with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
                (directory / 'stderr.log').open('w', encoding='utf-8') as err:
            p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=2400)
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE', p.returncode, flush=True)
    except subprocess.TimeoutExpired:
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
        print('TIMEOUT', flush=True)


if __name__ == '__main__':
    main()
