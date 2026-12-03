"""Closed-loop check of the v3 gate on the invisible-barrier run, and only that.

Question: does the traversal rule, once it is the gate's own code, execute without
exception and tighten exactly the queries the offline audit says it tightens?

Offline prediction (results/supercover_audit_20261120_v2, unseen_guarded): the same
1,084-query family replayed gives 446 clear / 4 undecidable instead of 448/2, with the
two new refusals at sequence 295 (sample frame 3834) and 358 (sample frame 4530) --
both after the recorded first contact at frame 3732. So the run is predicted to
reach contact at the same point and to differ only in the sliding phase.

This script does not start Isaac unless --launch is passed, so the configuration can
be assembled and inspected while the GPU is busy with another job. --launch also
waits for the resource gate used by the braking runners (memory < 2500 MiB, util < 40 %).
"""
import argparse
import hashlib
import json
import shutil
import subprocess
import time
from pathlib import Path

ROOT = Path(r'C:\Users\Administrator\Documents\ChatGPT\青苗计划')
OUT = ROOT / 'results/v3_gate_closed_loop_20261120'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
BASE = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded/config.json'
OFFLINE = ROOT / 'results/supercover_audit_20261120_v2'
SOURCE = ['guarded_inspection_v3.py', 'guarded_inspection_select.py']
CASES = [dict(name='unseen_v3', expected_refusal_sequences=[295, 358])]


def wait_for_resources():
    waiting = False
    while True:
        gpu = subprocess.check_output([NVIDIA, '--query-gpu=memory.used,utilization.gpu',
                                       '--format=csv,noheader,nounits'], text=True).strip()
        memory, util = [float(x.strip()) for x in gpu.split(',')]
        if memory < 2500 and util < 40:
            return
        if not waiting:
            print('WAIT resources', gpu, flush=True)
            waiting = True
        time.sleep(20)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--launch', action='store_true')
    args = ap.parse_args()

    OUT.mkdir(exist_ok=True)
    lock = OUT / 'launch.lock'
    if lock.exists():
        raise RuntimeError(f'{lock} exists: another launch is pending or done; not starting a second one')
    if (OUT / 'progress.json').exists():
        raise RuntimeError('refusing to overwrite a launched run; pick another OUT')
    lock.write_text(json.dumps(dict(pid=__import__('os').getpid(), launched_at=time.strftime('%Y-%m-%d %H:%M:%S'))))
    for stale in OUT.iterdir():
        if stale.name in ('PREREG.json', 'source') or stale.is_dir():
            if stale.is_dir():
                shutil.rmtree(stale)
            else:
                stale.unlink()
    src = OUT / 'source'
    src.mkdir()
    hashes = {}
    for name in SOURCE:
        shutil.copy2(ROOT / name, src / name)
        hashes[name] = hashlib.sha256((ROOT / name).read_bytes()).hexdigest()

    protocol = dict(
        schema='v3_gate_closed_loop_v1',
        case='results/guarded_fallback_gui_v2_20261119/unseen_guarded (invisible barrier, sparse map)',
        source_hashes=hashes,
        offline_reference=str(OFFLINE / 'report.json'),
        offline_prediction=dict(queries=450, clear=446, undecidable=4, blocked=0,
                                flips=[dict(sequence=295, sample_frame=3834),
                                       dict(sequence=358, sample_frame=4530)],
                                note='both flips fall after the recorded first contact at frame 3732'),
        primary_endpoint='integration: exit 0; every guarded_query record carries rule="two_tier_v3_supercover"; '
                         'the verdict stream matches the offline v3 verdicts up to the first divergence',
        secondary_endpoint='behaviour: first contact frame, minimum centre clearance, total contact frames, '
                           'peak force -- reported against the recorded run, not gated',
        criteria=dict(exit_code=0, rule_tag_every_guarded_query=True, no_exception_in_log=True),
        fixed_before_results=True,
        limitations=['one seed', 'invisible barrier: the gate is predicted to touch before the new refusals act',
                     'centre distance not body surface distance',
                     'single-variable change: the recorded v2 run environment with WM_GUARD_V3=1, WM_GUARD_V2 removed',
                     'GPU resource gate inherited from the braking runners'])
    (OUT / 'PREREG.json').write_text(json.dumps(protocol, indent=2, ensure_ascii=False))

    base = json.loads(BASE.read_text())
    case = CASES[0]
    directory = OUT / case['name']
    directory.mkdir()
    env = {k: v for k, v in __import__('os').environ.items() if not k.startswith('WM_')}
    # single-variable change: the recorded run's own environment, with the gate swapped
    env.update(base['environment'])
    env['WM_GUARD_V3'] = '1'
    env.pop('WM_GUARD_V2', None)
    cmd = base['command'].copy()
    cmd[cmd.index('--inspection') + 1] = str(directory)
    (directory / 'config.json').write_text(json.dumps(
        dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')}, hashes=hashes),
        indent=2))
    print('command:')
    print(' '.join(cmd))
    print('v3 env keys:', [k for k in env if k.startswith('WM_GUARD')])

    if not args.launch:
        print('prepared only (pass --launch to run when the GPU gate opens)')
        return

    wait_for_resources()
    print('START', case['name'], flush=True)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=case['name'])))
    with (directory / 'stdout.log').open('w', encoding='utf-8') as out, \
            (directory / 'stderr.log').open('w', encoding='utf-8') as err:
        p = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=1800)
    (directory / 'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
    print('DONE', case['name'], p.returncode, flush=True)
    (OUT / 'progress.json').write_text(json.dumps(dict(active=None, completed=1)))


if __name__ == '__main__':
    main()
