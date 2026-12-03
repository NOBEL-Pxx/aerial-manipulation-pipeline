"""Re-fly the six historical decision states, plus the two earlier certified frames.

Each run is the recorded invisible-barrier mission with one change: the refusal is
issued at a fixed sample index instead of when the gate's map verdict fails. That
replays the exact decision point the offline audit scored (tolerance 1-2 mm at the
earlier frame, 0 at the refusal frame) as a physical flight, and the 15 s fixed
window then reports what the airframe actually did: overshoot, drift from the
anchor, centre clearance to the box, and contact frames with peak force.

The trigger is a frame-indexed fixture, not a detector. Its only claim is that the
pose it starts from is the recorded pose, which is checked against the committed
flight.npy of the same mission before any number is quoted.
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
OUT = ROOT / 'results/state_refly_20261121'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded/config.json'
REFERENCE = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
SOURCE = ['campus_inspection.py', 'teleop_m1.py', 'collision_probe.py', 'live_index.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_select.py', 'campus_patrol.py', 'teleop_sources.py']

CASES = [
    dict(name='a3300_gap092', frame=3300, arm='pre-contact',
         offline='centre-to-face gap 0.924 m in the reference trajectory'),
    dict(name='a3340_gap060', frame=3340, arm='pre-contact',
         offline='gap 0.603 m'),
    dict(name='a3360_gap044', frame=3360, arm='pre-contact',
         offline='gap 0.443 m'),
    dict(name='a3380_gap028', frame=3380, arm='pre-contact',
         offline='gap 0.282 m, where the approach leg ends and the body slides along the face'),
    dict(name='g1_earlier_3732', frame=3732, arm='recorded-state',
         role='earliest certified frame of group 1',
         offline='stop certified here at 1-2 mm tolerance; the reference contact is already at frame 3615'),
    dict(name='g1_state_3786', frame=3786, arm='recorded-state',
         role='refusal state, 54 frames after the certified frame',
         offline='stop tolerance 0 at this frame'),
    dict(name='g1_state_3810', frame=3810, arm='recorded-state', role='refusal state, 78 frames after',
         offline='stop tolerance 0'),
    dict(name='g1_state_3834', frame=3834, arm='recorded-state', role='refusal state, 102 frames after',
         offline='stop tolerance 0'),
    dict(name='g2_earlier_4428', frame=4428, arm='recorded-state', role='earliest certified frame of group 2',
         offline='stop certified here, 1-2 mm tolerance'),
    dict(name='g2_state_4482', frame=4482, arm='recorded-state', role='refusal state, 54 frames after',
         offline='stop tolerance 0'),
    dict(name='g2_state_4506', frame=4506, arm='recorded-state', role='refusal state, 78 frames after',
         offline='stop tolerance 0'),
    dict(name='g2_state_4530', frame=4530, arm='recorded-state', role='refusal state, 102 frames after',
         offline='stop tolerance 0'),
]


def gpu_free():
    out = subprocess.check_output([NVIDIA, '--query-gpu=memory.used,memory.total',
                                   '--format=csv,noheader,nounits'], text=True).strip()
    used, total = [float(x.strip()) for x in out.split(',')]
    return total - used


def wait_for_resources(need_mib=2600, verbose=True):
    waiting = False
    while True:
        free = gpu_free()
        if free >= need_mib:
            return
        if verbose and not waiting:
            print(f'WAIT resources free={free:.0f} MiB < {need_mib}', flush=True)
            waiting = True
        time.sleep(20)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--launch', action='store_true')
    ap.add_argument('--cases', default=None, help='comma separated case names')
    ap.add_argument('--headless', action='store_true', default=False,
                    help='off by default: headless changes the RTX depth pipeline timing, '
                         'which moves the trajectory away from the GUI reference run')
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
        schema='state_refly_v1', cases=CASES,
        reference_run=str(REFERENCE), seed=0, dt=1 / 60,
        trigger='WM_AUDIT_REFUSE_FRAME: refusal issued when the global sample index reaches F',
        stop='brake: setpoint frozen at the position where the frame index was reached',
        window_s=15., eps_v_m_s=.02, eps_p_m=.05, exit_rule='none: judged on the last frame of the window',
        primary_endpoint='pose reproduction: |p_run(F) - p_recorded(F)| <= 20 mm and |v| within 10 mm/s, '
                         'otherwise the case is not a re-flight of that state',
        secondary_endpoint='overshoot, drift from anchor, minimum centre clearance to the box during the '
                           'window, contact frames and peak normal force',
        source_hashes=hashes, fixed_before_results=True, adaptation=False,
        arms=dict(
            pre_contact='four frames chosen from the reference trajectory centre-to-face profile '
                        '(0.92 / 0.60 / 0.44 / 0.28 m) before any of them was flown: does a stop from '
                        'each clear the box, and where does contact begin',
            recorded_state='the six decision states the offline audit scored, plus the two earlier '
                           'certified frames of each group: all of them sit after the reference contact '
                           'at frame 3615, so they can end the leg but cannot un-touch the arm'),
        limitations=['frame-indexed refusal input is a fixture, not a detector',
                     'single seed; the reference mission is deterministic at seed 0 (pose reproduction '
                     'reported per case, 0.0 mm when the GUI render path is used)',
                     'headless runs shift the RTX depth pipeline and move the trajectory (0.38 m at the '
                     'trigger frame on the discarded probe), so every case here runs the GUI path',
                     'centre distance, not body-surface distance; the arm reach is not in the 0.2505 m '
                     'inscribed radius and shows up in the contact frame instead',
                     'host also ran an unrelated CUDA job, so wall-clock timings of these runs are not quoted'],
    )
    prereg = OUT / 'PREREG.json'
    if not prereg.exists():
        prereg.write_text(json.dumps(protocol, indent=2, ensure_ascii=False))

    base = json.loads(BASE.read_text(encoding='utf-8'))
    names = [c for c in CASES if args.cases is None or c['name'] in args.cases.split(',')]
    for case in names:
        directory = OUT / case['name']
        if (directory / 'summary.json').exists():
            print('SKIP completed', case['name'], flush=True)
            continue
        directory.mkdir(exist_ok=True)
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
        env.pop('WM_FIXED_STOP_ANCHOR', None)
        env.pop('WM_AUDIT_REFUSE_DISTANCE_M', None)
        env.update(WM_EVIDENCE='1', WM_STOP_MODE='brake', WM_STOP_EPS_V_M_S='.02',
                   WM_STOP_EPS_P_M='.05', WM_STOP_WINDOW_S='15', WM_STOP_FIXED_S='15',
                   WM_GUARD_WAIT_S='15', WM_AUDIT_REFUSE_FRAME=str(case['frame']))
        cmd = base['command'].copy()
        cmd[cmd.index('--inspection') + 1] = str(directory)
        if args.headless:
            script = next(i for i, s in enumerate(cmd) if s.endswith('teleop_m1.py'))
            cmd.insert(script + 1, '--headless')
        (directory / 'config.json').write_text(json.dumps(
            dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
                 hashes=hashes, case=case), indent=2))
        print('command:', ' '.join(cmd), flush=True)
        if not args.launch:
            continue
        wait_for_resources()
        print('START', case['name'], flush=True)
        (OUT / 'progress.json').write_text(json.dumps(dict(active=case['name'],
                                                          started=time.strftime('%H:%M:%S'))))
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
