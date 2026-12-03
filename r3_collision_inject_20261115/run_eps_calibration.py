"""Calibrate the two stop bounds on the controller that is actually deployed.

The bounds in use (20 mm/s, 50 mm) were carried over from the exit-on-threshold protocol,
where they doubled as the loop's exit rule. Once the window is fixed, they can be derived
from the controller instead: measure its residual at rest on a calibration set, set the
bounds from that distribution by a rule written down before the runs, and then apply them
to the fifteen validation cells and the two arms, which were flown before this calibration
and are therefore not part of it.

Calibration cells are deliberately disjoint from the validation grid in both speed and
distance, and their refusal distances are far enough above the braking law that no
contact can occur --- a residual at rest cannot be read from a run that is still sliding
along the box.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/eps_calibration_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
CASES = [(.25, .85), (.25, 1.10), (.45, .90), (.45, 1.15),
         (.60, 1.05), (.60, 1.25), (.85, 1.20), (1.15, 1.40)]
SOURCE = ['campus_inspection.py', 'teleop_m1.py', 'collision_probe.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_v3.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']
BASE = ROOT / 'results/fixed_anchor_audit_20261120/fixed_anchor_delay02/config.json'


def wait_for_resources():
    waiting = False
    while True:
        gpu = subprocess.check_output([NVIDIA, '--query-gpu=memory.used,utilization.gpu',
                                       '--format=csv,noheader,nounits'], text=True).strip()
        memory, util = [float(x.strip()) for x in gpu.split(',')]
        if memory < 2500 and util < 40:
            return
        if not waiting:
            print('WAIT resources', gpu, flush=True); waiting = True
        time.sleep(10)


def main():
    OUT.mkdir(exist_ok=True)
    src = OUT / 'source'
    src.mkdir(exist_ok=True)
    for name in SOURCE:
        if (ROOT / name).exists():
            shutil.copy2(ROOT / name, src / name)
    hashes = {n: hashlib.sha256((ROOT / n).read_bytes()).hexdigest()
              for n in SOURCE if (ROOT / n).exists()}
    protocol = dict(
        schema='eps_calibration_v1',
        cases=[dict(name=f'c{speed:.2f}_d{distance:.2f}', reference_speed_m_s=speed,
                    refused_at_centre_distance_m=distance) for speed, distance in CASES],
        disjoint_from=dict(speeds=[.35, .70, 1.00],
                           distances=[.40, .70, 1.00, .38, .47, .60, .69, .78]),
        window_s=15., exit_rule='none',
        measured='residual speed and anchor error at the last frame of a fixed 15 s window, contact-free',
        rule=dict(
            eps_v='smallest integer mm/s >= 2.0 * max residual speed over the calibration set, '
                  'never above the 20 mm/s in use',
            eps_p='smallest integer mm >= 2.0 * max anchor error over the calibration set plus 1 mm, '
                  'never above the 50 mm in use',
            why_factor_2='the bound must not be tighter than the controller can hold with margin, '
                         'and must not be loosened after seeing the validation data'),
        validation_set='results/fixed_window_stop_20261120 (15 cells + 2 arms, flown before calibration)',
        source_hashes=hashes, fixed_before_results=True, adaptation=False,
        limitations=['refusal input is a truth-based fixture', 'one seed',
                     'the calibration set shares the scene and controller with the validation set'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False), encoding='utf-8')

    base = json.loads(BASE.read_text(encoding='utf-8'))
    for speed, distance in CASES:
        name = f'c{speed:.2f}_d{distance:.2f}'
        directory = OUT / name
        if (directory / 'summary.json').exists():
            print('SKIP completed', name, flush=True); continue
        directory.mkdir(exist_ok=True)
        wait_for_resources()
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
        env.pop('WM_FIXED_STOP_ANCHOR', None)
        env.update(WM_STOP_MODE='brake', WM_STOP_EPS_V_M_S='.02', WM_STOP_EPS_P_M='.05',
                   WM_STOP_WINDOW_S='15', WM_STOP_FIXED_S='15', WM_GUARD_WAIT_S='15',
                   WM_GUARD_SPEED_FACTOR=str(speed / .5),
                   WM_AUDIT_REFUSE_DISTANCE_M=str(distance))
        cmd = base['command'].copy()
        cmd[cmd.index('--inspection') + 1] = str(directory)
        (directory / 'config.json').write_text(json.dumps(
            dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
                 hashes=hashes), indent=2))
        print('START', name, flush=True)
        (OUT / 'progress.json').write_text(json.dumps(dict(active=name)))
        try:
            with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
                    (directory / 'stderr.log').open('w', encoding='utf-8') as err:
                proc = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=2400)
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code=proc.returncode)))
            print('DONE', name, proc.returncode, flush=True)
        except subprocess.TimeoutExpired:
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
            print('TIMEOUT', name, flush=True)
        time.sleep(20)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, completed=len(CASES))))
    print('ALL DONE', flush=True)


if __name__ == '__main__':
    main()
