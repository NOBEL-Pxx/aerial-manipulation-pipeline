"""Closed-loop exact-volume branch at the first recorded decision state (r35).

The centre arm is an existing run on the same scene and seed
(results/guarded_fallback_gui_v2_20261119/visible_guarded).  This script re-runs
that mission with one change: the live gate uses the closed capsule--AABB
predicate instead of the 3x3x3 centre block.  At the first query both arms see
the same map (4,890 known-free and 532 occupied cells) and the same pose
[0,0,7.943] at 0.390 m/s.  The only comparison claimed is that decision and the
physical stop that follows; no second seed and no alternate map are introduced.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import time
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/exact_branch_r35'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE = ROOT / 'results/guarded_fallback_gui_v2_20261119/visible_guarded/config.json'
CENTER = ROOT / 'results/guarded_fallback_gui_v2_20261119/visible_guarded'
SOURCE = ['campus_inspection.py', 'live_index.py', 'exact_geometry.py',
          'teleop_m1.py', 'collision_probe.py', 'guarded_inspection.py',
          'guarded_inspection_v2.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']
CASE = dict(name='visible_exact_la04_w15_r35', mode='only', lookahead='.4',
            unknown='veto', fixed='15',
            role='exact capsule-AABB branch at the first common decision state')


def gpu_free():
    out = subprocess.check_output([NVIDIA, '--query-gpu=memory.used,memory.total',
                                   '--format=csv,noheader,nounits'], text=True).strip()
    used, total = [float(x.strip()) for x in out.split(',')]
    return total - used


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--launch', action='store_true')
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    src = OUT / 'source'
    src.mkdir(exist_ok=True)
    for name in SOURCE:
        if (ROOT / name).exists():
            shutil.copy2(ROOT / name, src / name)
    hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
              for name in SOURCE if (ROOT / name).exists()}
    protocol = dict(
        schema='exact_gate_branch_v1', case=CASE,
        centre_arm=str(CENTER.relative_to(ROOT)), seed=0, dt=1 / 60,
        first_state=dict(position=[3.588902700357721e-06, -3.5339890018804e-06,
                                   7.943436622619629],
                          velocity=[-1.210069331136765e-05, -1.5561854525003582e-06,
                                    0.39005613327026367],
                          map='4,890 known-free / 532 occupied in both arms',
                          centre_verdict='clear', exact_verdict='unknown',
                          note='the exact arm is run from the same config; the '
                               'first map is checked after the run'),
        change='live_index.stop_certificate exact=True via WM_EXACT_VOLUME=1; '
               'the 3x3x3 centre block is replaced by the closed capsule-AABB predicate',
        stop='fixed-anchor brake, 15 s window, no exit on threshold',
        source_hashes=hashes, fixed_before_results=True, adaptation=False,
        limitations=['single seed', 'one scene', 'same simulator and depth path',
                     'the gate reads the map it builds; the first-map equality is '
                     'checked against the logged deltas, not assumed'])

    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))
    directory = OUT / CASE['name']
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
    env.update(WM_EVIDENCE='1', WM_GUARDED='1', WM_GUARD_V2='1',
               WM_STOP_MODE='brake', WM_STOP_EPS_V_M_S='.02',
               WM_STOP_EPS_P_M='.05', WM_STOP_WINDOW_S='15',
               WM_STOP_FIXED_S='15', WM_GUARD_WAIT_S='15',
               WM_PROSPECTIVE='only', WM_PROSPECTIVE_LOOKAHEAD_S='.4',
               WM_PROSPECTIVE_UNKNOWN='veto', WM_PROSPECTIVE_MIN_SPEED_M_S='.05',
               WM_EXACT_VOLUME='1', WM_TIME_INDEX='1')
    cmd = base['command'].copy()
    cmd[cmd.index('--inspection') + 1] = str(directory)
    (directory / 'config.json').write_text(json.dumps(
        dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
             hashes=hashes, case=CASE, base=str(BASE)), indent=2))
    print('command:', ' '.join(cmd), flush=True)
    print('env:', {k: v for k, v in env.items() if k.startswith('WM_')}, flush=True)
    if not args.launch:
        return
    while gpu_free() < 2600:
        print('WAIT resources free', gpu_free(), flush=True)
        time.sleep(20)
    print('START', CASE['name'], flush=True)
    try:
        with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
                (directory / 'stderr.log').open('w', encoding='utf-8') as err:
            p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=1200)
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE', p.returncode, flush=True)
    except subprocess.TimeoutExpired:
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
        print('TIMEOUT', flush=True)


if __name__ == '__main__':
    main()
