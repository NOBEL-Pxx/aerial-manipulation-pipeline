"""Does the v3 traversal rule change the physical outcome, or only the label?

The earlier v3 run answered integration and label agreement, not causation: in the
invisible-barrier scene the two extra refusals land after the recorded first contact,
so nothing they decided could have prevented it. Here the gate decides before contact
exists (visible barrier, gate blocks at 0.8776 m centre clearance), and the fallback
is the same stop controller in both arms:

  arm A: WM_GUARD_V2=1   (deployed gate)
  arm B: WM_GUARD_V3=1   (exact supercover traversal)

One variable differs. If B stops at a different place or time than A, the traversal
rule changed the flight; if it does not, v3 only relabels queries.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/v3_visible_causal_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE = ROOT / 'results/guarded_fallback_gui_v2_20261119/visible_guarded/config.json'
SOURCE = ['campus_inspection.py', 'teleop_m1.py', 'collision_probe.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_v3.py', 'guarded_inspection_select.py']
ARMS = [dict(name='visible_v2_brake', gate='WM_GUARD_V2'),
        dict(name='visible_v3_brake', gate='WM_GUARD_V3')]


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
    src = OUT / 'source'; src.mkdir(exist_ok=True)
    for name in SOURCE:
        shutil.copy2(ROOT / name, src / name)
    hashes = {n: hashlib.sha256((ROOT / n).read_bytes()).hexdigest() for n in SOURCE}
    protocol = dict(
        schema='v3_visible_causal_v1',
        question='does the exact-supercover traversal change the stop decision, not just the label',
        scene='results/guarded_fallback_gui_v2_20261119/visible_guarded (barrier labelled before the leg)',
        arms=[a['name'] for a in ARMS],
        single_variable='gate rule only; stop controller, scene, seed, delay, speed identical',
        stop_mode='brake: setpoint frozen at refusal, certified when |v|<=0.02 m/s and |p-p_anchor|<=0.05 m',
        primary_endpoint='stop position, stop frame, clearance at stop, contact presence',
        secondary_endpoint='query verdict counts per arm (label change)',
        source_hashes=hashes, fixed_before_results=True, adaptation=False,
        limitations=['one scene, one seed', 'both arms use the same stop controller',
                     'fixture-free: the gate decides on its own map, no external refusal input'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))
    base = json.loads(BASE.read_text(encoding='utf-8'))
    for arm in ARMS:
        directory = OUT / arm['name']
        if (directory / 'summary.json').exists():
            print('SKIP', arm['name'], flush=True); continue
        directory.mkdir(exist_ok=True)
        wait_for_resources()
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update(base['environment'])
        env.pop('WM_GUARD_V2', None); env.pop('WM_GUARD_V3', None)
        env.update({arm['gate']: '1', 'WM_STOP_MODE': 'brake', 'WM_STOP_AUDIT': '1',
                    'WM_STOP_EPS_V_M_S': '.02', 'WM_STOP_EPS_P_M': '.05',
                    'WM_STOP_WINDOW_S': '15'})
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
                p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=1800)
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
            print('DONE', arm['name'], p.returncode, flush=True)
        except subprocess.TimeoutExpired:
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
            print('TIMEOUT', arm['name'], flush=True)
        time.sleep(20)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, completed=len(ARMS))))
    print('ALL DONE', flush=True)


if __name__ == '__main__':
    main()
