"""Matched physical trials; v3 changes only explicit vertical reference velocity."""
from pathlib import Path
import concurrent.futures, json, subprocess, sys, time

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/loaded_lift_v3'

def run(job):
    controller,mass,seed=job
    folder=OUT/f'{controller}_mass{int(mass*1000):03d}_seed{seed}'
    folder.mkdir(parents=True,exist_ok=True)
    command=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),
             '--headless','--physical-grasp','--hover-controller',controller,
             '--grasp-mass',str(mass),'--grasp-jitter','.001','--grasp-seed',str(seed),
             '--grasp-output',str(folder),'--hold','0']
    (folder/'command.json').write_text(json.dumps(command,ensure_ascii=False,indent=2),encoding='utf-8')
    with (folder/'console.log').open('w',encoding='utf-8') as log:
        result=subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=300)
    path=folder/'summary.json'
    summary=json.loads(path.read_text()) if path.exists() else {'error':'no summary','exit':result.returncode}
    print(json.dumps(dict(job=job,**summary),ensure_ascii=False),flush=True)
    return dict(job=job,**summary)

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    jobs=[(controller,mass,1106) for controller in ('v2','v3') for mass in (.02,.1)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        results=list(pool.map(run,jobs))
    (OUT/'ab.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
