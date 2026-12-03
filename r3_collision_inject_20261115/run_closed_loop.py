"""Corrected closed loop: predictive refusal, permit withdrawal, physical stop.

Two evidence semantics are deliberately separated.  ``unknown=veto`` is the strict
F_cert containment rule; ``unknown=allow`` is an occupied-only sensitivity control
and is never called a known-free certificate.  Predictive (0.4 s) and reactive
(0 s) forms use the same map, controller and seed.  Every run holds the full 15 s
physical window after refusal.

The v1 pilot is retained only as an invalid pilot: it queried the braking sweep
along -v and its PREREG misstated the unknown-cell policy.  The corrected index
applies map deltas in place and queries along +v.  Per-frame timings of the index
update, the guard block and the stop query are written to timing.json.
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
OUT = ROOT / 'results/closed_loop_20261121'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASES = dict(
    visible=ROOT / 'results/v3_visible_causal_20261120/visible_v2_brake/config.json',
    unseen=ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded/config.json',
)
SOURCE = ['campus_inspection.py', 'live_index.py', 'teleop_m1.py', 'collision_probe.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_select.py', 'campus_patrol.py', 'teleop_sources.py']

CASES = [
    dict(name='visible_containment_la04_w15', base='visible', mode='only', lookahead='.4',
         unknown='veto', fixed='15',
         role='strict stop sweep contained in known-free; full 15 s physical window'),
    dict(name='visible_occupied_la04_w15', base='visible', mode='only', lookahead='.4',
         unknown='allow', fixed='15',
         role='occupied-only sensitivity, 0.4 s lookahead; not a known-free certificate'),
    dict(name='visible_occupied_la00_w15', base='visible', mode='only', lookahead='0.0',
         unknown='allow', fixed='15',
         role='occupied-only reactive control without lookahead'),
    dict(name='visible_check_la04_w15', base='visible', mode='check', lookahead='.4',
         unknown='allow', fixed='15',
         role='deployed map rule plus occupied-only stop check'),
    dict(name='unseen_occupied_la04_w15', base='unseen', mode='only', lookahead='.4',
         unknown='allow', fixed='15',
         role='negative control: the map never saw the box'),
]


def gpu_free():
    out = subprocess.check_output([NVIDIA, '--query-gpu=memory.used,memory.total',
                                   '--format=csv,noheader,nounits'], text=True).strip()
    used, total = [float(x.strip()) for x in out.split(',')]
    return total - used


def wait_for_resources(need_mib=2600):
    waiting = False
    while True:
        free = gpu_free()
        if free >= need_mib:
            return
        if not waiting:
            print(f'WAIT resources free={free:.0f} MiB < {need_mib}', flush=True)
            waiting = True
        time.sleep(20)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--launch', action='store_true')
    ap.add_argument('--cases', default=None)
    ap.add_argument('--headless', action='store_true', default=False,
                    help='off by default: headless shifts the RTX depth pipeline and '
                         'changes the trajectory')
    args = ap.parse_args()

    OUT.mkdir(exist_ok=True)
    src = OUT / 'source'
    src.mkdir(exist_ok=True)
    for name in SOURCE:
        if (ROOT / name).exists():
            shutil.copy2(ROOT / name, src / name)
    hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
              for name in SOURCE if (ROOT / name).exists()}
    protocol = dict(
        schema='closed_loop_prospective_v2_corrected', cases=CASES, seed=0, dt=1 / 60,
        errata=['The v1 pilot queried the braking sweep along -v; v2 uses +v.',
                'The v1 index copied both map sets per frame; v2 applies set deltas in place.',
                'The v1 PREREG said unknown cells vetoed although its launcher passed allow; '
                'v2 registers the policy separately for every arm.',
                'All v2 arms hold the physical stop for the full 15 s window.'],
        certificate=dict(radius_m=.4330, latency_s=.467, decel_m_s2=2.85,
                         lookahead_s=.4, sweep_step_m=.02,
                         containment='unknown cells veto; strict F_cert containment',
                         occupied_only='unknown cells do not veto; sensitivity only, not F_cert containment',
                         cells='3x3x3 block around every 2 cm sweep station on the 0.75 m lattice'),
        decision_interval_frames=24,
        stop='brake at refusal; leg exits only when |v| <= 0.02 m/s and |p - anchor| <= 0.05 m',
        primary_endpoint='the chain is executed inside the loop: certificate verdict recorded at the frame '
                         'the permit is withdrawn, anchor frozen, stop certified by its own bounds, and the '
                         'measured minimum centre clearance and contact reported for the same run',
        secondary_endpoint='number of decision ticks where the map rule permitted but the certificate did not '
                           '(the gap the predictive rule closes), and per-frame index cost against 16.67 ms',
        source_hashes=hashes, fixed_before_results=True, adaptation=False,
        limitations=['single seed', 'centre distance not body-surface distance',
                     'the certificate reads the same depth map the gate reads; on the unseen arm that map '
                     'never contained the box, so the arm is a control, not a failure of the chain',
                     'the occupied-only arms are sensitivity controls and are never called known-free certificates',
                     'the containment arm is expected to refuse before useful travel if its stop sweep is unmapped; '
                     'that is reported as a task-utility cost, not hidden',
                     'host also ran an unrelated CUDA job; timings are an upper bound, not a quiet-machine number'],
    )
    (OUT / 'PREREG_CORRECTED.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))

    names = [c for c in CASES if args.cases is None or c['name'] in args.cases.split(',')]
    for case in names:
        directory = OUT / case['name']
        if (directory / 'summary.json').exists():
            print('SKIP completed', case['name'], flush=True)
            continue
        directory.mkdir(exist_ok=True)
        base = json.loads(BASES[case['base']].read_text(encoding='utf-8'))
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
        for key in ('WM_FIXED_STOP_ANCHOR', 'WM_AUDIT_REFUSE_DISTANCE_M', 'WM_AUDIT_REFUSE_FRAME',
                    'WM_PROSPECTIVE'):
            env.pop(key, None)
        env.update(WM_EVIDENCE='1', WM_GUARDED='1', WM_GUARD_V2='1', WM_STOP_MODE='brake',
                   WM_STOP_EPS_V_M_S='.02', WM_STOP_EPS_P_M='.05', WM_STOP_WINDOW_S='15',
                   WM_STOP_FIXED_S=case['fixed'], WM_GUARD_WAIT_S='15',
                   WM_PROSPECTIVE=case['mode'],
                   WM_PROSPECTIVE_LOOKAHEAD_S=case['lookahead'],
                   WM_PROSPECTIVE_UNKNOWN=case['unknown'],
                   WM_PROSPECTIVE_MIN_SPEED_M_S='.05',
                   WM_TIME_INDEX='1')
        cmd = base['command'].copy()
        cmd[cmd.index('--inspection') + 1] = str(directory)
        if args.headless:
            script = next(i for i, s in enumerate(cmd) if s.endswith('teleop_m1.py'))
            cmd.insert(script + 1, '--headless')
        (directory / 'config.json').write_text(json.dumps(
            dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
                 hashes=hashes, case=case, base=str(BASES[case['base']])), indent=2))
        print('command:', ' '.join(cmd), flush=True)
        print('env:', {k: v for k, v in env.items() if k.startswith('WM_PROSP')}, flush=True)
        if not args.launch:
            continue
        wait_for_resources()
        print('START', case['name'], flush=True)
        (OUT / 'progress.json').write_text(json.dumps(dict(
            active=case['name'], started=time.strftime('%H:%M:%S'))))
        try:
            with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
                    (directory / 'stderr.log').open('w', encoding='utf-8') as err:
                p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=2400)
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
            print('DONE', case['name'], p.returncode, flush=True)
        except subprocess.TimeoutExpired:
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
            print('TIMEOUT', case['name'], flush=True)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, results_done=True,
                                                      finished=time.strftime('%H:%M:%S'))))
    print('ALL DONE', flush=True)


if __name__ == '__main__':
    main()
