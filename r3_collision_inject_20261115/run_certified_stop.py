"""Certified-stop grid: does a controller-level stop command actually reach rest?

Change of one variable against the 15-cell holdout runs: the guarded fallback now
commands a stop (setpoint frozen at the refusal position) instead of re-anchoring the
setpoint to the drifting body every frame (zero velocity error -> no deceleration).
The leg ends only when |v| <= eps_v and |p - p_anchor| <= eps_p, or the stop window
expires; attitude is logged on every frame so the brake transient can be reported.

Files are hashed before results exist; the grid and the thresholds are frozen.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/certified_stop_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
APPR = {.35: .337, .70: .674, 1.: .798}
LAW = dict(tau=0.467, a=2.85, r_body=0.2505)
GRID9 = [(s, d) for s in (.35, .70, 1.) for d in (.40, .70, 1.00)]
HOLD6 = [(.35, .38), (.35, .47), (.70, .60), (.70, .69), (1., .69), (1., .78)]
CASES = GRID9 + HOLD6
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
                          margin_mm=round((distance - thr) * 1e3, 1),
                          predicted_surface_gap_m=round(distance - LAW['r_body'], 4),
                          predicted_brake_distance_m=round(LAW['tau'] * v + v * v / (2 * LAW['a']), 4)))
    protocol = dict(
        schema='certified_stop_grid_v1', cases=CASES, seed=0, dt=1 / 60, delay_s=.2,
        stop_mode='brake: setpoint frozen at the refusal position',
        control_change='one variable against braking_boundary_holdout_20261120 (hold -> brake)',
        criteria=dict(eps_v_m_s=.02, eps_p_m=.05, window_s=15.,
                      contact_after_halt_frames_free=True),
        primary_endpoint='certified_stop within the window: speed <= eps_v and anchor error <= eps_p',
        secondary_endpoint='contact frames during the stop, peak force, attitude transient',
        attitude_logged=['quat_wxyz', 'euler_deg'],
        cells=cells, source_hashes=hashes, fixed_before_results=True, adaptation=False,
        limitations=['the refusal input is an externally scheduled truth-based fixture, not a detector',
                     'one seed', 'centre distance not body surface distance',
                     'brake moments come from the same airframe integrator as the hold runs'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))

    base = json.loads((ROOT / 'results/fixed_anchor_audit_20261120/fixed_anchor_delay02/config.json').read_text())
    for speed, distance in CASES:
        name = f'v{speed:.2f}_d{distance:.2f}'
        directory = OUT / name
        if (directory / 'summary.json').exists():
            print('SKIP completed', name, flush=True); continue
        directory.mkdir(exist_ok=True)
        wait_for_resources()
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update(base['environment'])
        env.pop('WM_FIXED_STOP_ANCHOR', None)
        env.update(WM_GUARD_SPEED_FACTOR=str(speed / .5),
                   WM_AUDIT_REFUSE_DISTANCE_M=str(distance),
                   WM_STOP_MODE='brake', WM_STOP_EPS_V_M_S='.02', WM_STOP_EPS_P_M='.05',
                   WM_STOP_WINDOW_S='15', WM_GUARD_WAIT_S='15')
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
                p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=1800)
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
            print('DONE', name, p.returncode, flush=True)
        except subprocess.TimeoutExpired:
            (directory / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
            print('TIMEOUT', name, flush=True)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, completed=len(CASES))))
    print('ALL DONE', flush=True)


if __name__ == '__main__':
    main()
