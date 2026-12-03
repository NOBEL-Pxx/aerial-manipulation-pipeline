"""Small pilot corpus, whole episodes split before fitting any policy."""
from pathlib import Path
import concurrent.futures,subprocess,sys,json
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/yaw90_grasp_v1/demonstrations'
def run(seed,arm_motion=0):
    folder=OUT/f'seed_{seed}';folder.mkdir(parents=True,exist_ok=True)
    if (folder/'summary.json').exists():
        return json.loads((folder/'summary.json').read_text())
    command=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless','--physical-grasp',
       '--hover-controller','v3','--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),
       '--grasp-seed',str(seed),'--grasp-jitter','.003','--grasp-output',str(folder),'--hold','0']
    if arm_motion:command+=['--grasp-arm-motion',str(arm_motion)]
    (folder/'command.json').write_text(json.dumps(command,ensure_ascii=False,indent=2),encoding='utf-8')
    with (folder/'console.log').open('w',encoding='utf-8') as log:
        subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=600)
    path=folder/'summary.json'
    r=json.loads(path.read_text()) if path.exists() else {'combined_pass':False,'error':'no summary'}
    print(json.dumps({'seed':seed,'combined_pass':r['combined_pass'],'lift_mm':r.get('lift_min_mm'),'error':r.get('error')}),flush=True)
    return dict(r,seed=seed)
if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'protocol.json').write_text(json.dumps(dict(seeds=list(range(1500,1512)),train=list(range(1500,1508)),
       validation=[1508,1509],test=[1510,1511],jitter_xy_m=.003,mass_kg=.02,cube_size_m=.03,
       scope='state-only pilot; oracle object state; no claim of visual-policy or causal improvement'),indent=2),encoding='utf-8')
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:rows=list(pool.map(run,range(1500,1512)))
    (OUT/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
