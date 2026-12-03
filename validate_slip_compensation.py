"""Matched v3 low-friction tests. No friction coefficient enters slip control."""
from pathlib import Path
import concurrent.futures,json,subprocess,sys

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/slip_compensation_v1'

def run(job):
    adaptive,mu,seed=job
    folder=OUT/f'{"adaptive" if adaptive else "fixed"}_mu{int(mu*1000):03d}_seed{seed}'
    folder.mkdir(parents=True,exist_ok=True)
    command=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless',
        '--physical-grasp','--hover-controller','v3','--grasp-pair-friction','--grasp-friction',str(mu),
        '--grasp-seed',str(seed),'--grasp-jitter','.001','--grasp-output',str(folder),'--hold','0']
    if adaptive:command.append('--grip-adaptive')
    (folder/'command.json').write_text(json.dumps(command,ensure_ascii=False,indent=2),encoding='utf-8')
    with (folder/'console.log').open('w',encoding='utf-8') as log:
        result=subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=300)
    path=folder/'summary.json'
    summary=json.loads(path.read_text()) if path.exists() else {'error':'no summary','exit':result.returncode}
    print(json.dumps(dict(job=job,**summary),ensure_ascii=False),flush=True)
    return dict(job=job,**summary)

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    jobs=[(adaptive,mu,1106) for adaptive in (False,True) for mu in (.1,.05)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        results=list(pool.map(run,jobs))
    (OUT/'pilot.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
