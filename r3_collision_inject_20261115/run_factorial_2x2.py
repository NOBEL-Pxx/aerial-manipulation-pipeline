"""Fly the 2x2 factorial closed-loop: corridor enumeration x ring geometry.

The previous visible-scene comparison swapped the sampled corridor for the voxel
walk and left the ring as the code interprets it (+-0.55 m rounded to +-1 cell).
This runner holds the two choices apart, four arms, one scene, one seed, one
controller, one stop protocol:

  sample_impl   samples + rounded ring   (the v2 rule, re-flown here)
  walk_impl     walk    + rounded ring   (the v3 rule, re-flown here)
  walk_doc      walk    + documented ring 0.55 m
  sample_doc    samples + documented ring 0.55 m

Nothing else differs: the base config is the visible-scene arm that produced the
0.200 m comparison, and the stop controller is the fixed 15 s window used by the
second-gate arms.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/factorial_2x2_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE = ROOT / 'results/v3_visible_causal_20261120/visible_v2_brake/config.json'
SOURCE = ['campus_inspection.py', 'teleop_m1.py', 'collision_probe.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_v3.py', 'guarded_inspection_v4.py',
          'guarded_inspection_factor.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']
ARMS = [
    dict(name='sample_impl', corridor='sample', ring='impl'),
    dict(name='walk_impl', corridor='walk', ring='impl'),
    dict(name='walk_doc', corridor='walk', ring='doc'),
    dict(name='sample_doc', corridor='sample', ring='doc'),
]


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
        schema='factorial_2x2_v1',
        arms=[dict(name=a['name'], corridor=a['corridor'], ring=a['ring']) for a in ARMS],
        design='two factors, two levels each, one scene and one seed; no arm changes anything else',
        factor_corridor='sample: cells of 0.2 m samples of the commanded segment (v2); '
                        'walk: Amanatides-Woo cell walk of the same segment (v3)',
        factor_ring='impl: +-0.55 m offsets rounded onto the 0.75 m lattice, i.e. +-1 cell '
                    'per axis (v2, v3); doc: the segment thickened by 0.55 m and intersected '
                    'with the lattice, no rounding of the dilation (v4)',
        base=str(BASE.relative_to(ROOT)),
        stop_controller='brake, setpoint frozen at refusal, fixed 15 s window, judged at the deadline',
        primary_endpoint='first refusal query, refusal position and clearance, window-end speed '
                         'and anchor error, contact frames',
        secondary_endpoint='query verdict counts; which factor moves the refusal frame',
        source_hashes=hashes, fixed_before_results=True,
        limitations=['one scene, one seed, one controller',
                     'the two factors are the ones this paper has named; other discretisations exist'])

    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False), encoding='utf-8')

    for arm in ARMS:
        directory = OUT / arm['name']
        if (directory / 'summary.json').exists():
            print('SKIP completed', arm['name'], flush=True); continue
        directory.mkdir(exist_ok=True)
        wait_for_resources()
        base = json.loads(BASE.read_text(encoding='utf-8'))
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
        for key in ('WM_GUARD_V2', 'WM_GUARD_V3', 'WM_GUARD_V4', 'WM_GUARD_V4_RADIUS',
                    'WM_GUARD_FACTOR', 'WM_F_CORRIDOR', 'WM_F_RING', 'WM_F_RADIUS',
                    'WM_FIXED_STOP_ANCHOR'):
            env.pop(key, None)
        env.update(WM_GUARD_FACTOR='1', WM_F_CORRIDOR=arm['corridor'], WM_F_RING=arm['ring'],
                   WM_F_RADIUS='0.55', WM_STOP_MODE='brake', WM_STOP_AUDIT='1',
                   WM_STOP_EPS_V_M_S='.02', WM_STOP_EPS_P_M='.05',
                   WM_STOP_WINDOW_S='15', WM_STOP_FIXED_S='15', WM_GUARD_WAIT_S='15')
        cmd = base['command'].copy()
        cmd[cmd.index('--inspection') + 1] = str(directory)
        (directory / 'config.json').write_text(json.dumps(
            dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
                 hashes=hashes), indent=2))
        print('START', arm['name'], flush=True)
        (OUT / 'progress.json').write_text(json.dumps(dict(active=arm['name'])))
        try:
            with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
                    (directory / 'stderr.log').open('w', encoding='utf-8') as err:
                proc = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=2400)
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code=proc.returncode)))
            print('DONE', arm['name'], proc.returncode, flush=True)
        except subprocess.TimeoutExpired:
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
            print('TIMEOUT', arm['name'], flush=True)
        time.sleep(20)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, completed=len(ARMS))))
    print('ALL DONE', flush=True)


if __name__ == '__main__':
    main()
