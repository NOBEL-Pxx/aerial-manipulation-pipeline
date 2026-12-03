"""Closed-loop test of the compiled exact volume gate.

One case, same scene, controller, seed and 15 s stop window as the strict
centre-predicate arm.  The only change is the gate's geometric object: the
3x3x3 centre block is replaced by the closed capsule--AABB predicate in the
live index.  This answers whether the corrected predicate can run inside the
loop and what it does to mission utility.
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
OUT = ROOT / 'results/exact_gate_r33'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE = ROOT / 'results/v3_visible_causal_20261120/visible_v2_brake/config.json'
SOURCE = ['campus_inspection.py', 'live_index.py', 'exact_geometry.py',
          'teleop_m1.py', 'collision_probe.py', 'guarded_inspection.py',
          'guarded_inspection_v2.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']

CASE = dict(name='visible_exact_la04_w15b', mode='only', lookahead='.4',
            unknown='veto', fixed='15',
            role='exact capsule-AABB stop sweep in the live loop, strict known-free')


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
        schema='exact_gate_closed_loop_v1', case=CASE, seed=0, dt=1 / 60,
        change='live_index.stop_certificate exact=True via WM_EXACT_VOLUME=1; '
               'closed capsule-AABB against the same 0.75 m lattice and sets',
        certificate=dict(radius_m=.4330, latency_s=.467, decel_m_s2=2.85,
                         lookahead_s=.4, sweep_step_m=.02,
                         containment='unknown cells veto; exact closed volume',
                         decision_interval_frames=24),
        stop='brake at refusal; leg exits only when |v| <= 0.02 m/s and |p - anchor| <= 0.05 m',
        source_hashes=hashes, fixed_before_results=True, adaptation=False,
        limitations=['single seed', 'one scene', 'the gate reads the same depth map',
                     'the exact predicate is compiled and first-call JIT is excluded from query_ms '
                     'only after the function has been invoked once; the first decision is reported separately'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))

    directory = OUT / CASE['name']
    directory.mkdir(exist_ok=True)
    # The simulator refuses to append to an existing journal; clear only the
    # artifacts this script produced on an earlier attempt.
    for stale in ('evidence.jsonl', 'summary.json', 'timing.json', 'flight.npy',
                  'global_frames.jsonl', 'exit.json', 'stdout.log', 'stderr.log'):
        p = directory / stale
        if p.exists():
            p.unlink()
    base = json.loads(BASE.read_text(encoding='utf-8'))
    env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
    env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
    for key in ('WM_FIXED_STOP_ANCHOR', 'WM_AUDIT_REFUSE_DISTANCE_M', 'WM_AUDIT_REFUSE_FRAME',
                'WM_PROSPECTIVE'):
        env.pop(key, None)
    env.update(WM_EVIDENCE='1', WM_GUARDED='1', WM_GUARD_V2='1', WM_STOP_MODE='brake',
               WM_STOP_EPS_V_M_S='.02', WM_STOP_EPS_P_M='.05', WM_STOP_WINDOW_S='15',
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
            p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=2400)
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE', p.returncode, flush=True)
    except subprocess.TimeoutExpired:
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
        print('TIMEOUT', flush=True)


if __name__ == '__main__':
    main()

