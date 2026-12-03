"""Distance refinement with audited frozen modules, not current shared sources."""
import json,os,sys,subprocess,hashlib,time
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
BASE=ROOT/'results/braking_boundary_20261120'
OUT=ROOT/'results/braking_refinement_20261121'
CASES=[(.7,.5),(.7,.6),(.7,.65),(.35,.45),(.35,.5),(.35,.6)]
def main():
    OUT.mkdir(exist_ok=False)
    original=json.loads((BASE/'PREREG.json').read_text())
    source=BASE/'source'
    assert all(hashlib.sha256((source/n).read_bytes()).hexdigest()==h for n,h in original['source_hashes'].items())
    protocol=dict(schema='braking_distance_refinement_v1',cases=CASES,dt=1/60,delay_s=.2,
        source=str(source),source_hashes=original['source_hashes'],
        criteria=original['criteria'],seed=0,post_halt_steps=300,
        fixture=original['fixture'],note='new distance conditions; no gain fitting; final GUI hold excluded from scored physics window')
    (OUT/'PREREG.json').write_text(json.dumps(protocol,indent=2))
    base=json.loads((BASE/'v0.70_d0.70/config.json').read_text())
    for index,(speed,distance) in enumerate(CASES):
        while True:
            tasks=subprocess.check_output(['powershell','-NoProfile','-Command',"@(Get-CimInstance Win32_Process | Where-Object {$_.Name -eq 'python.exe' -and $_.CommandLine -like '*envs*thesis*'}).Count"],text=True).strip()
            memory,util=map(float,subprocess.check_output(['nvidia-smi','--query-gpu=memory.used,utilization.gpu','--format=csv,noheader,nounits'],text=True).strip().split(','))
            if tasks=='0' and memory<2500 and util<40:break
            time.sleep(10)
        name=f'v{speed:.2f}_d{distance:.2f}';out=OUT/name;out.mkdir()
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')};env.update(base['environment'])
        env.update(WM_GUARD_SPEED_FACTOR=str(speed/.5),WM_AUDIT_REFUSE_DISTANCE_M=str(distance))
        args=base['command'][base['command'].index('--inspection'):].copy()
        args[1]=str(out)
        if index==len(CASES)-1:
            args[args.index('--hold')+1]='900';args+=['--vehicle-shots',str(out/'vehicle_shots')]
        entry=ROOT/'teleop_m1.py'
        code=f"import sys;sys.path.insert(0,{str(source)!r});p={str(source/'teleop_m1.py')!r};exec(compile(open(p,encoding='utf-8').read(),{str(entry)!r},'exec'),{{'__name__':'__main__','__file__':{str(entry)!r}}})"
        cmd=[sys.executable,'-u','-X','utf8','-c',code]+args
        (out/'config.json').write_text(json.dumps(dict(command=cmd,environment={k:v for k,v in env.items() if k.startswith('WM_')}),indent=2))
        (OUT/'progress.json').write_text(json.dumps(dict(active=name)))
        print('START',name,flush=True)
        with (out/'stdout.log').open('w',encoding='utf-8') as stdout,(out/'stderr.log').open('w',encoding='utf-8') as stderr:
            p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=stdout,stderr=stderr,timeout=1800)
        (out/'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE',name,p.returncode,flush=True)
        if p.returncode:raise RuntimeError('Invalid run: '+name)
    (OUT/'progress.json').write_text(json.dumps(dict(active=None,completed=6)))
if __name__=='__main__':main()
