"""Fly the second gate closed-loop, at the documented radius and at one cell per axis.

The offline audit found that the deployed rule reproduces the independent rule only when
the independent rule is given a radius of one cell (0.75 m), not the documented 0.55 m;
at 0.55 m it clears exactly one recorded query --- the one whose refusal the visible-scene
causal experiment reports. These three arms test that on the simulator:

  visible_v4_cell   visible scene, second gate, radius 0.75 m  (arm expected to reproduce v3)
  visible_v4_doc    visible scene, second gate, radius 0.55 m  (the documented rule)
  unseen_v4_cell    unseen scene,  second gate, radius 0.75 m  (replication where v3 refused)

Stop controller, scene, seed and delay are those of the v3 arms; one variable differs.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/second_gate_v4_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE_VISIBLE = ROOT / 'results/v3_visible_causal_20261120/visible_v2_brake/config.json'
BASE_UNSEEN = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded/config.json'
SOURCE = ['campus_inspection.py', 'teleop_m1.py', 'collision_probe.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_v3.py', 'guarded_inspection_v4.py',
          'guarded_inspection_select.py', 'campus_patrol.py', 'teleop_sources.py']
ARMS = [
    dict(name='visible_v4_cell', base=BASE_VISIBLE, radius='0.75'),
    dict(name='visible_v4_doc', base=BASE_VISIBLE, radius='0.55'),
    dict(name='unseen_v4_cell', base=BASE_UNSEEN, radius='0.75'),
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
        schema='second_gate_v4_v1',
        arms=[dict(name=a['name'], radius=a['radius'], base=str(a['base'].relative_to(ROOT)))
              for a in ARMS],
        claim='the second gate, flown closed-loop, decides the same leg as the deployed rule '
              'only when its dilation is one cell per axis',
        single_variable='gate rule (and, between the two visible arms, its dilation radius)',
        stop_controller='identical to the v3 arms: brake, setpoint frozen at refusal, 15 s window',
        primary_endpoint='refusal presence and position, stop position, contact presence and count',
        secondary_endpoint='query verdict counts per arm',
        source_hashes=hashes, fixed_before_results=True,
        limitations=['one scene per arm, one seed',
                     'the unseen arm keeps WM_ABLATE_BOX off: its barrier must stay unlabelled'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False), encoding='utf-8')

    for arm in ARMS:
        directory = OUT / arm['name']
        if (directory / 'summary.json').exists():
            print('SKIP completed', arm['name'], flush=True); continue
        directory.mkdir(exist_ok=True)
        wait_for_resources()
        base = json.loads(arm['base'].read_text(encoding='utf-8'))
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
        for key in ('WM_GUARD_V2', 'WM_GUARD_V3', 'WM_GUARD_V4', 'WM_GUARD_V4_RADIUS',
                    'WM_FIXED_STOP_ANCHOR'):
            env.pop(key, None)
        env.update(WM_GUARD_V4='1', WM_GUARD_V4_RADIUS=arm['radius'],
                   WM_STOP_MODE='brake', WM_STOP_AUDIT='1',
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
