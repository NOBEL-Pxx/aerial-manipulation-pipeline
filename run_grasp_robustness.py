"""OAT robustness at fixed controller/asset; three paired +/-1mm starts per case."""
from pathlib import Path
import subprocess,sys,json,time,concurrent.futures
ROOT=Path(__file__).parent;OUT=ROOT/'results/grasp_robustness';OUT.mkdir(exist_ok=True)
CASES=[('legacy_base',.02,.03,.8,False),('mass010',.01,.03,.8,False),
       ('mass050',.05,.03,.8,False),('mass100',.10,.03,.8,False),
       ('size020',.02,.02,.8,False),('size040',.02,.04,.8,False),
       *[('pair_mu'+str(int(mu*1000)).zfill(3),.02,.03,mu,True) for mu in (.8,.4,.2,.1,.05)]]
manifest=dict(cases=CASES,repeats=3,seeds=[1106,1107,1108],jitter_xy_m=.001,
    thrust_model='baseline010',mount_rotation_changed=False,target_jaw_force_N=1.,
    note='known size and true object position used by planner; not vision robustness',
    criteria=dict(lift_min_mm=80,relative_slip_max_mm=5,contact_pct_min=95,force_peak_N_max=4,
                  lift_hold_height_error_max_mm=5,lift_hold_tilt_max_deg=1.2,saturation_pct_max=1))
(OUT/'protocol.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')

def run(case,rep):
    name,mass,size,mu,pair=case;folder=OUT/name/f'repeat_{rep}'
    folder.mkdir(parents=True,exist_ok=True)
    command=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless',
        '--physical-grasp','--thrust-model','baseline010','--grasp-control','compliant',
        '--grasp-mass',str(mass),'--grasp-size',str(size),'--grasp-friction',str(mu),
        '--grasp-seed',str(1106+rep),'--grasp-jitter','.001','--grasp-output',str(folder),'--hold','0']
    if pair:command.append('--grasp-pair-friction')
    (folder/'command.json').write_text(json.dumps(command,ensure_ascii=False,indent=2),encoding='utf-8')
    start=time.monotonic()
    with (folder/'console.log').open('w',encoding='utf-8') as log:
        result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,cwd=ROOT,timeout=300)
    path=folder/'summary.json'
    summary=json.loads(path.read_text()) if path.exists() else dict(error='no summary',exit_code=result.returncode)
    summary.update(case=name,repeat=rep,wall_s=time.monotonic()-start)
    print(json.dumps(summary,ensure_ascii=False),flush=True)
    return summary

if __name__=='__main__':
    jobs=[(case,rep) for case in CASES for rep in range(3)]
    results=[]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        futures=[pool.submit(run,*job) for job in jobs]
        for future in concurrent.futures.as_completed(futures):
            try:results.append(future.result())
            except Exception as exc:results.append(dict(error=str(exc)))
            (OUT/'progress.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
    (OUT/'results.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
