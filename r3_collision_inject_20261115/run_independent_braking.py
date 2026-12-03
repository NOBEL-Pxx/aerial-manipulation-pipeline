"""Two held-out approach groups, all four previously bracketed endpoints."""
import json,os,sys,subprocess,hashlib,time
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
BASE=ROOT/'results/braking_boundary_20261120'
OUT=ROOT/'results/independent_braking_20261121'
GROUPS=[('entry171',171,20.),('entry293',293,36.)]
ENDPOINTS=[(.35,.4),(.35,.45),(.7,.65),(.7,.7)]
def main():
    OUT.mkdir(exist_ok=False)
    original=json.loads((BASE/'PREREG.json').read_text());source=BASE/'source'
    assert all(hashlib.sha256((source/n).read_bytes()).hexdigest()==h for n,h in original['source_hashes'].items())
    cases=[dict(name=f'{g}_v{v:.2f}_d{d:.2f}',group=g,seed=s,barrier_distance=b,speed=v,distance=d)
           for g,s,b in GROUPS for v,d in ENDPOINTS]
    protocol=dict(schema='independent_approach_braking_v1',cases=cases,source=str(source),
        source_hashes=original['source_hashes'],criteria=original['criteria'],dt=1/60,
        jitter_m=6.,delay_s=.2,post_halt_steps=300,
        independence='new seeded goal xy/height jitter plus new obstacle distance; verify actual approach states, not seeds alone',
        expected_endpoint_labels={'0.35_0.40':False,'0.35_0.45':True,'0.70_0.65':False,'0.70_0.70':True},
        no_postselection=True,fixture=original['fixture'])
    (OUT/'PREREG.json').write_text(json.dumps(protocol,indent=2))
    config=json.loads((BASE/'v0.70_d0.70/config.json').read_text())
    for index,case in enumerate(cases):
        while True:
            task=subprocess.check_output(['powershell','-NoProfile','-Command',"@(Get-CimInstance Win32_Process | Where-Object {$_.Name -eq 'python.exe' -and $_.CommandLine -like '*envs*thesis*'}).Count"],text=True).strip()
            mem,util=map(float,subprocess.check_output(['nvidia-smi','--query-gpu=memory.used,utilization.gpu','--format=csv,noheader,nounits'],text=True).strip().split(','))
            if task=='0' and mem<2500 and util<40:break
            time.sleep(10)
        d=OUT/case['name'];d.mkdir()
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')};env.update(config['environment'])
        env.update(WM_GUARD_SPEED_FACTOR=str(case['speed']/.5),WM_AUDIT_REFUSE_DISTANCE_M=str(case['distance']),
            WM_SEED=str(case['seed']),WM_JITTER='6',WM_BARRIER_DIST=str(case['barrier_distance']))
        args=config['command'][config['command'].index('--inspection'):].copy();args[1]=str(d)
        if index==len(cases)-1:
            args[args.index('--hold')+1]='900';args+=['--vehicle-shots',str(d/'vehicle_shots')]
        entry=ROOT/'teleop_m1.py'
        code=f"import sys;sys.path.insert(0,{str(source)!r});p={str(source/'teleop_m1.py')!r};exec(compile(open(p,encoding='utf-8').read(),{str(entry)!r},'exec'),{{'__name__':'__main__','__file__':{str(entry)!r}}})"
        cmd=[sys.executable,'-u','-X','utf8','-c',code]+args
        (d/'config.json').write_text(json.dumps(dict(command=cmd,environment={k:v for k,v in env.items() if k.startswith('WM_')}),indent=2))
        (OUT/'progress.json').write_text(json.dumps(dict(active=case['name'])))
        print('START',case['name'],flush=True)
        with (d/'stdout.log').open('w',encoding='utf-8') as stdout,(d/'stderr.log').open('w',encoding='utf-8') as stderr:
            p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=stdout,stderr=stderr,timeout=1800)
        (d/'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE',case['name'],p.returncode,flush=True)
        if p.returncode:raise RuntimeError('Invalid run; retain data')
    (OUT/'progress.json').write_text(json.dumps(dict(active=None,completed=8)))
if __name__=='__main__':main()
