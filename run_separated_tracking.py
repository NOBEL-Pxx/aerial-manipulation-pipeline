"""Preregister splits before starting new PhysX collection."""
from pathlib import Path
import subprocess,sys,json,concurrent.futures
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/separated_causal_v5'
def run(seed):
    out=OUT/f'seed_{seed}';out.mkdir(parents=True,exist_ok=True)
    cmd=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless','--physical-grasp','--causal-calibration-only',
        '--separated-causal','--tool-tracking','geometry_velocity','--causal-configs','30','--causal-seed',str(seed),
        '--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),'--causal-output',str(out),'--hold','0']
    (out/'command.json').write_text(json.dumps(cmd,indent=2))
    with (out/'console.log').open('w',encoding='utf-8') as log:r=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=1800)
    result=dict(seed=seed,exit=r.returncode,complete=(out/'factorial.npz').exists());print(json.dumps(result),flush=True);return result
if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    protocol=dict(seeds=[1906,1907,1908],configs=30,train=list(range(18)),validation=list(range(18,24)),test=list(range(24,30)),
        mechanisms='B-A direct controlled effect; C-A reference-mediated effect; D-B-C+A interaction. These are target-policy effects, not internal joint force ground truth.',
        gates=dict(direct_position_R2=.9,reference_position_R2=.9,total_position_R2=.9,position_MAE_m=.0001,null_m=1e-7),
        correction='3 coefficients on independent smooth reference basis; +/-3mm bound; derivative-consistent velocity',
        action_comparison='same MLP architecture/budget/seeds: ordinary, causal residual, shuffled residual; held-out configurations and fresh PhysX seeds',
        controller='baseline010/hover_v3 unchanged; no contact; no controller core edits',
        success='prediction gate before training; control benefit only if held-out PhysX tracking improves, no increased motor saturation')
    path=OUT/'protocol.json'
    if path.exists():assert json.loads(path.read_text())==protocol
    else:path.write_text(json.dumps(protocol,indent=2))
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:results=list(pool.map(run,[1906,1907,1908]))
    (OUT/'collection_status.json').write_text(json.dumps(results,indent=2))
