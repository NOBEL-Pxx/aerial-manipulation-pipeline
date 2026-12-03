"""Re-fly the invisible-box run with the evidence labels that decision used.

The recorded run logs, for each gate query, the cells it visited (sample_cells)
but not what the map said about them; the replay therefore had to rebuild
occupancy from map deltas, and two verdicts (unseen 295, 358) could not be
rebuilt that way. This run keeps the same rule, scene, seed and controller and
adds the labels of the very cells each verdict was computed over, so a third
party can recompute every decision without reconstructing the map.
"""
import hashlib, json, os, shutil, subprocess, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BASE_DIR = ROOT / 'results/guarded_fallback_gui_v2_20261119/unseen_guarded'
OUT = ROOT / 'results/journal_snapshot_20261120/unseen_snapshot'
NVIDIA = r'C:\Windows\System32\nvidia-smi.exe'
SOURCE = ['campus_inspection.py', 'teleop_m1.py', 'collision_probe.py',
          'guarded_inspection.py', 'guarded_inspection_v2.py',
          'guarded_inspection_v3.py', 'guarded_inspection_select.py',
          'campus_patrol.py', 'teleop_sources.py']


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
    OUT.mkdir(parents=True, exist_ok=True)
    src = OUT / 'source'
    src.mkdir(exist_ok=True)
    for name in SOURCE:
        if (ROOT / name).exists():
            shutil.copy2(ROOT / name, src / name)
    hashes = {n: hashlib.sha256((ROOT / n).read_bytes()).hexdigest()
              for n in SOURCE if (ROOT / n).exists()}
    (OUT / 'PREREG.json').write_text(json.dumps(dict(
        schema='journal_snapshot_v1',
        purpose='per-decision evidence labels: cells visited and their map state at the decision',
        replicate_of=str(BASE_DIR.relative_to(ROOT)),
        expectation='same verdict sequence, same trajectory as the replicate',
        source_hashes=hashes, fixed_before_results=True), indent=2), encoding='utf-8')

    base = json.loads((BASE_DIR / 'config.json').read_text(encoding='utf-8'))
    env = {k: v for k, v in os.environ.items() if not k.startswith('WM_')}
    env.update({k: v for k, v in base['environment'].items() if isinstance(v, str)})
    for key in ('WM_GUARD_V2', 'WM_GUARD_V3', 'WM_GUARD_V4', 'WM_GUARD_V4_RADIUS',
                'WM_GUARD_FACTOR', 'WM_F_CORRIDOR', 'WM_F_RING', 'WM_F_RADIUS'):
        env.pop(key, None)
    env.update(WM_GUARD_V2='1', WM_EVIDENCE='1')
    cmd = base['command'].copy()
    cmd[cmd.index('--inspection') + 1] = str(OUT)
    (OUT / 'config.json').write_text(json.dumps(
        dict(command=cmd, environment={k: v for k, v in env.items() if k.startswith('WM_')},
             hashes=hashes), indent=2))
    wait_for_resources()
    print('START unseen_snapshot', flush=True)
    try:
        with (OUT / 'stdout.log').open('w', encoding='utf-8') as out, \
                (OUT / 'stderr.log').open('w', encoding='utf-8') as err:
            proc = subprocess.run(cmd, cwd=ROOT, env=env, stdout=out, stderr=err, timeout=4800)
        (OUT / 'exit.json').write_text(json.dumps(dict(exit_code=proc.returncode)))
        print('DONE unseen_snapshot', proc.returncode, flush=True)
    except subprocess.TimeoutExpired:
        (OUT / 'exit.json').write_text(json.dumps(dict(exit_code='timeout')))
        print('TIMEOUT unseen_snapshot', flush=True)


if __name__ == '__main__':
    main()
