from pathlib import Path
import subprocess,sys,json,concurrent.futures
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/world_model_w1w6_v1/verified'
def run(seed):
    out=OUT/f'seed_{seed}';out.mkdir(parents=True,exist_ok=True)
    cmd=[sys.executable,'-u','-X','utf8','teleop_m1.py','--headless','--world-model-demo','--tool-tracking','legacy',
        '--causal-output',str(out),'--causal-seed',str(seed),'--hold','0','--follower-asset','assets/mounted_arl_so101_down_yaw_m90_candidate.usda']
    (out/'command.json').write_text(json.dumps(cmd,indent=2))
    with (out/'console.log').open('w',encoding='utf-8') as log:r=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=600)
    result=dict(seed=seed,exit=r.returncode,complete=(out/'report.json').exists());print(json.dumps(result),flush=True);return result
if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    protocol=json.loads((OUT.parent/'protocol.json').read_text())
    protocol['revision']='Verify planned commands without counterfactual future inputs; pre-run source/base dependency hashes'
    (OUT/'protocol.json').write_text(json.dumps(protocol,indent=2))
    with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:rows=list(pool.map(run,[2106,2107,2108]))
    (OUT/'status.json').write_text(json.dumps(rows,indent=2))
