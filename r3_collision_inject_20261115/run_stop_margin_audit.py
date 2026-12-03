"""Paired one-factor stop-margin audit; persistent oracle and guard unchanged."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/stop_margin_audit_20261119'
CASES = [('baseline',3.,1.,0.), ('wait27',2.7,1.,0.),
         ('wait33',3.3,1.,0.), ('speed110',3.,1.1,0.), ('delay02',3.,1.,.2)]

def main():
    OUT.mkdir(exist_ok=False)
    source = OUT/'source'
    source.mkdir()
    names = ['teleop_m1.py','campus_inspection.py','collision_probe.py',
             'guarded_inspection.py','guarded_inspection_v2.py','guarded_inspection_select.py']
    hashes = {}
    for name in names:
        shutil.copy2(ROOT/name,source/name)
        hashes[name] = hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    protocol = dict(schema='stop_margin_global_frames_v1', cases=CASES, hashes=hashes,
        dt=1/60, seed=0, oracle='unchanged persistent AABB free withdrawal',
        delay='FIFO delay of applied position reference at every physics tick; requested reference restored after tick',
        outcomes=['contact before halt','contact in 300-frame post-halt settling',
                  'full-run minimum center distance','actual approach velocity'],
        limits=['single seed','one-factor comparisons, no interactions','directional body reach is not exact whole-body signed distance'])
    (OUT/'PREREG.json').write_text(json.dumps(protocol,indent=2),encoding='utf-8')
    original = ROOT/'results/guarded_fallback_gui_v2_ablate_20261119/unseen_guarded_ablate/config.json'
    base = json.loads(original.read_text())
    for name,wait,speed,delay in CASES:
        directory = OUT/name
        directory.mkdir()
        env = {k:v for k,v in os.environ.items() if not k.startswith('WM_')}
        env.update(base['environment'])
        env.update(WM_STOP_AUDIT='1',WM_GUARD_WAIT_S=str(wait),
                   WM_GUARD_SPEED_FACTOR=str(speed),WM_COMMAND_DELAY_S=str(delay))
        command = [sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),
            '--inspection',str(directory),'--playback-rate','8','--hold','0',
            '--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),
            '--campus-usd',base['command'][-1]]
        (directory/'config.json').write_text(json.dumps(dict(command=command,environment={k:v for k,v in env.items() if k.startswith('WM_')}),indent=2))
        print('START',name,flush=True)
        with (directory/'stdout.log').open('w',encoding='utf-8') as stdout, (directory/'stderr.log').open('w',encoding='utf-8') as stderr:
            process = subprocess.run(command,cwd=ROOT,env=env,stdout=stdout,stderr=stderr,timeout=900)
        print('DONE',name,process.returncode,flush=True)
        if process.returncode:
            raise RuntimeError('Inspect logs: '+name)

if __name__ == '__main__':
    main()
