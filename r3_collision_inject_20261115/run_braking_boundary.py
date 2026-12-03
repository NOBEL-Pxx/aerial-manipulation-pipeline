"""Pre-registered held-out speed x externally triggered refusal-distance grid."""
import hashlib,json,os,shutil,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/braking_boundary_20261120'
CASES=[(v,d) for v in [.35,.70,1.] for d in [1.,.70,.40]]
def wait_for_resources():
    waiting=False
    while True:
        tasks=subprocess.check_output(['powershell','-NoProfile','-Command',
            "@(Get-CimInstance Win32_Process | Where-Object {$_.Name -eq 'python.exe' -and $_.CommandLine -like '*iou_dist.py*'}).Count"],text=True).strip()
        gpu=subprocess.check_output(['nvidia-smi','--query-gpu=memory.used,utilization.gpu','--format=csv,noheader,nounits'],text=True).strip()
        memory,util=[float(x.strip()) for x in gpu.split(',')]
        if tasks=='0' and memory<2500 and util<40:return
        if not waiting:print('WAIT resources',tasks,gpu,flush=True);waiting=True
        time.sleep(10)
def main():
    OUT.mkdir(exist_ok=False);source=OUT/'source';source.mkdir()
    baseline=json.loads((ROOT/'baselines/fixed_anchor_v1_20261120/MANIFEST.json').read_text())
    hashes={}
    for name in baseline['source_hashes']:
        shutil.copy2(ROOT/name,source/name)
        hashes[name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    protocol=dict(schema='fixed_anchor_braking_boundary_v1',cases=CASES,seed=0,dt=1/60,
        delay_s=.2,wait_s=3.,post_halt_steps=300,
        baseline=str(ROOT/'baselines/fixed_anchor_v1_20261120'),source_hashes=hashes,
        fixture='externally schedule first refusal at center-to-AABB distance; override preceding map verdicts; not a navigation/detection test',
        criteria=dict(full_contact_frames=0,final_anchor_error_m=.05,final_speed_m_s=.02),
        fixed_before_results=True,adaptation=False,
        limitations=['coarse tested grid, no continuous guarantee','one seed','center distance not body surface distance'])
    (OUT/'PREREG.json').write_text(json.dumps(protocol,indent=2))
    base=json.loads((ROOT/'results/fixed_anchor_audit_20261120/fixed_anchor_delay02/config.json').read_text())
    for speed,distance in CASES:
        wait_for_resources()
        name=f'v{speed:.2f}_d{distance:.2f}'
        directory=OUT/name;directory.mkdir()
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')}
        env.update(base['environment'])
        env.update(WM_GUARD_SPEED_FACTOR=str(speed/.5),WM_AUDIT_REFUSE_DISTANCE_M=str(distance))
        cmd=base['command'].copy();cmd[cmd.index('--inspection')+1]=str(directory)
        (directory/'config.json').write_text(json.dumps(dict(command=cmd,environment={k:v for k,v in env.items() if k.startswith('WM_')},hashes=hashes),indent=2))
        print('START',name,flush=True)
        (OUT/'progress.json').write_text(json.dumps(dict(active=name)))
        with (directory/'stdout.log').open('w',encoding='utf-8') as out,(directory/'stderr.log').open('w',encoding='utf-8') as err:
            p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=out,stderr=err,timeout=900)
        (directory/'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE',name,p.returncode,flush=True)
        if p.returncode:raise RuntimeError('Invalid run; stop and inspect without overwriting')
    (OUT/'progress.json').write_text(json.dumps(dict(active=None,completed=9)))
if __name__=='__main__':main()
