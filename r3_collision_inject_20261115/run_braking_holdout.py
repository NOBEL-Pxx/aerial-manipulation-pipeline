"""Held-out validation of the 9-cell closure law: 2 distances per speed, predicted before running.

Prediction rule (frozen from the 9-cell fit, NOT refit on these cells):
    c(v) = tau*v + v^2/(2*a),  tau=0.467 s, a=2.85 m/s^2
    contact iff  d_refuse_cmd  <  r_body + c(v_appr)   (evaluated on the measured refusal distance)
Cells are placed ~45 mm either side of the predicted threshold so that the law's own
residual band (+5.9/-11.0/+13.5 mm) cannot decide the outcome.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/braking_boundary_holdout_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
LAW = dict(tau=0.467, a=2.85, r_body=0.2505)
CASES = [(.35, .38), (.35, .47), (.70, .60), (.70, .69), (1., .69), (1., .78)]
# measured approach speed per reference speed, taken from the 9-cell run (1.00 saturates)
APPR = {.35: .337, .70: .674, 1.: .798}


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
    OUT.mkdir(exist_ok=False)
    source = OUT / 'source'; source.mkdir()
    baseline = json.loads((ROOT / 'baselines/fixed_anchor_v1_20261120/MANIFEST.json').read_text())
    hashes = {}
    for name in baseline['source_hashes']:
        shutil.copy2(ROOT / name, source / name)
        hashes[name] = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
    preds = []
    for speed, distance in CASES:
        v = APPR[speed]; thr = threshold(v)
        preds.append(dict(case=f'v{speed:.2f}_d{distance:.2f}', reference_speed_m_s=speed,
                          assumed_approach_m_s=v, predicted_threshold_m=round(thr, 4),
                          commanded_distance_m=distance, margin_mm=round((distance - thr) * 1e3, 1),
                          prediction='contact' if distance < thr else 'clear'))
    protocol = dict(schema='braking_boundary_holdout_v1', cases=CASES, seed=0, dt=1 / 60,
                    delay_s=.2, wait_s=3., post_halt_steps=300,
                    law=LAW, law_source='fit on results/braking_boundary_20261120 (5 points, 2 params)',
                    baseline=str(ROOT / 'baselines/fixed_anchor_v1_20261120'), source_hashes=hashes,
                    fixture='externally schedule first refusal at center-to-AABB distance; override preceding map verdicts; not a navigation/detection test',
                    primary_endpoint='contact presence vs pre-registered prediction',
                    secondary_endpoint='post-halt convergence: final_anchor_error<=0.05 m, final_speed<=0.02 m/s',
                    criteria=dict(full_contact_frames=0, final_anchor_error_m=.05, final_speed_m_s=.02),
                    predictions=preds, fixed_before_results=True, adaptation=False,
                    limitations=['two points per speed, no continuous guarantee', 'one seed',
                                 'center distance not body surface distance',
                                 'prediction assumes approach speed repeats the 9-cell value; measured value is re-checked and reported'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))
    base = json.loads((ROOT / 'results/fixed_anchor_audit_20261120/fixed_anchor_delay02/config.json').read_text())
    for speed, distance in CASES:
        wait_for_resources()
        name = f'v{speed:.2f}_d{distance:.2f}'
        directory = OUT / name; directory.mkdir()
        env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
        env.update(base['environment'])
        env.update(WM_GUARD_SPEED_FACTOR=str(speed / .5), WM_AUDIT_REFUSE_DISTANCE_M=str(distance))
        cmd = base['command'].copy(); cmd[cmd.index('--inspection') + 1] = str(directory)
        (directory / 'config.json').write_text(json.dumps(dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')}, hashes=hashes), indent=2))
        print('START', name, flush=True)
        (OUT / 'progress.json').write_text(json.dumps(dict(active=name)))
        with (directory / 'stdout.log').open('w', encoding='utf-8') as out, (directory / 'stderr.log').open('w', encoding='utf-8') as err:
            p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=900)
        (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE', name, p.returncode, flush=True)
        if p.returncode:
            raise RuntimeError('Invalid run; stop and inspect without overwriting')
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, completed=len(CASES))))
    print('ALL DONE', flush=True)


if __name__ == '__main__':
    main()
