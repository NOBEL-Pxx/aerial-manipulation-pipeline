"""Fixed-window stop protocol: judge the stop at a pre-registered deadline, not at the
moment the thresholds are crossed.

The previous grid exited the stop loop as soon as |v| <= eps_v and |p - p_ref| <= eps_p,
so the reported terminal speed was the exit condition reflected back (19.97 mm/s against a
20 mm/s bound). Here the loop runs the pre-registered 15 s window to its last frame
regardless of when the bounds are met; entry time is reported, exit is not permitted.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/fixed_window_stop_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
APPR = {.35: .337, .70: .674, 1.: .798}
LAW = dict(tau=0.467, a=2.85, r_body=0.2505)
GRID9 = [(s, d) for s in (.35, .70, 1.) for d in (.40, .70, 1.00)]
HOLD6 = [(.35, .38), (.35, .47), (.70, .60), (.70, .69), (1., .69), (1., .78)]
CASES = GRID9 + HOLD6
ARMS = [('arm_visible_v2', ROOT / 'results/v3_visible_causal_20261120/visible_v2_brake/config.json'),
        ('arm_visible_v3', ROOT / 'results/v3_visible_causal_20261120/visible_v3_brake/config.json')]
SOURCE = ['campus_inspection.py', 'teleop_m1.py', 'collision_probe.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_v3.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']


def threshold(v):
    return LAW['r_body'] + LAW['tau'] * v + v * v / (2 * LAW['a'])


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
    hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
              for name in SOURCE if (ROOT / name).exists()}
    cells = []
    for speed, distance in CASES:
        v = APPR[speed]; thr = threshold(v)
        cells.append(dict(case=f'v{speed:.2f}_d{distance:.2f}', reference_speed_m_s=speed,
                          assumed_approach_m_s=v, predicted_threshold_m=round(thr, 4),
                          commanded_refusal_distance_m=distance,
                          margin_mm=round((distance - thr) * 1e3, 1)))
    protocol = dict(
        schema='fixed_window_stop_v1', cases=CASES,
        arms=[name for name, _ in ARMS], seed=0, dt=1 / 60, delay_s=.2,
        stop_mode='brake: setpoint frozen at the refusal position',
        window_s=15., eps_v_m_s=.02, eps_p_m=.05,
        exit_rule='none: the loop runs the whole 15 s window; the verdict is read at the last frame',
        primary_endpoint='inside both bounds at the last frame of the fixed window, and no contact anywhere in it',
        secondary_endpoint='entry time, post-entry rebound in speed, post-entry drift from the entry position',
        why='the earlier grid exited when the bounds were met (19.967 mm/s against a 20 mm/s bound), so the reported margin was the exit condition reflected back',
        source_hashes=hashes, fixed_before_results=True, adaptation=False,
        limitations=['refusal input is a truth-based fixture, not a detector',
                     'one seed', 'centre distance not body surface distance'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))

    base = json.loads((ROOT / 'results/fixed_anchor_audit_20261120/fixed_anchor_delay02/config.json').read_text())
    jobs = []
    for speed, distance in CASES:
        env_extra = dict(WM_GUARD_SPEED_FACTOR=str(speed / .5),
                         WM_AUDIT_REFUSE_DISTANCE_M=str(distance))
        jobs.append((f'v{speed:.2f}_d{distance:.2f}', base, base['environment'], env_extra))
    for name, cfg_path in ARMS:
        cfg = json.loads(cfg_path.read_text(encoding='utf-8'))
        jobs.append((name, cfg, cfg['environment'], {}))

    for name, cfg, base_env, extra in jobs:
        directory = OUT / name
        if (directory / 'summary.json').exists():
            print('SKIP completed', name, flush=True); continue
        directory.mkdir(exist_ok=True)
        wait_for_resources()
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update({k: v for k, v in base_env.items() if isinstance(v, str)})
        env.pop('WM_FIXED_STOP_ANCHOR', None)
        env.update(WM_STOP_MODE='brake', WM_STOP_EPS_V_M_S='.02', WM_STOP_EPS_P_M='.05',
                   WM_STOP_WINDOW_S='15', WM_STOP_FIXED_S='15', WM_GUARD_WAIT_S='15')
        env.update(extra)
        cmd = cfg['command'].copy()
        cmd[cmd.index('--inspection') + 1] = str(directory)
        (directory / 'config.json').write_text(json.dumps(
            dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
                 hashes=hashes), indent=2))
        print('START', name, flush=True)
        (OUT / 'progress.json').write_text(json.dumps(dict(active=name)))
        try:
            with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
                    (directory / 'stderr.log').open('w', encoding='utf-8') as err:
                p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=2400)
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
            print('DONE', name, p.returncode, flush=True)
        except subprocess.TimeoutExpired:
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
            print('TIMEOUT', name, flush=True)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, completed=len(jobs))))
    print('ALL DONE', flush=True)


if __name__ == '__main__':
    main()
