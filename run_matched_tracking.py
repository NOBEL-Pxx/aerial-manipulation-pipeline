from pathlib import Path
import subprocess,concurrent.futures,sys,json
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/matched_causal_v4'
def run(seed):
    p=OUT/f'seed_{seed}';p.mkdir(exist_ok=True)
    cmd=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless','--physical-grasp','--causal-calibration-only',
        '--matched-causal','--tool-tracking','geometry_velocity','--causal-configs','50','--causal-seed',str(seed),
        '--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),'--causal-output',str(p),'--hold','0']
    (p/'command.json').write_text(json.dumps(cmd,ensure_ascii=False,indent=2),encoding='utf-8')
    with (p/'console.log').open('w',encoding='utf-8') as log:subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=1200)
    result=dict(seed=seed,complete=(p/'pairs.npz').exists());print(json.dumps(result),flush=True);return result
if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    (OUT/'protocol.json').write_text(json.dumps(dict(seeds=[1806,1807,1808],configs=50,train=list(range(32)),validation=list(range(32,40)),test=list(range(40,50)),
        horizon_s=1,amplitude_rad=[.015,.03],frequency_Hz=[.25,.65],gripper='open g=1',
        target='remaining body response after subtracting regenerated geometric position/velocity references',
        gates=dict(residual_position_delta_R2=.90,residual_position_MAE_m=.0001,residual_attitude_delta_R2=.90),
        conditional_next='only compare action priors if every seed passes held-out residual-response gates'),indent=2),encoding='utf-8')
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:rows=list(pool.map(run,[1806,1807,1808]))
    (OUT/'collection_status.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
