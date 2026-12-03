from pathlib import Path
import subprocess,sys,json
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/world_model_w1w6_v1/current_static'
if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    protocol=dict(seeds=[2206,2207,2208],settle_s=8,measure_s=5,scale_min=.95,wz_max=.02,delta_peak_max_N=3,
        regime='yaw90, geometry_velocity, hover_v3, compliant open gripper, baseline010 yaw arm .07 unchanged')
    (OUT/'protocol.json').write_text(json.dumps(protocol,indent=2))
    results=[]
    for seed in protocol['seeds']:
        p=OUT/f'seed_{seed}';p.mkdir(exist_ok=True)
        cmd=[sys.executable,'-u','-X','utf8','teleop_m1.py','--headless','--static-acceptance','--physical-grasp','--causal-calibration-only',
            '--tool-tracking','geometry_velocity','--causal-seed',str(seed),'--causal-output',str(p),'--hold','0',
            '--follower-asset','assets/mounted_arl_so101_down_yaw_m90_candidate.usda']
        (p/'command.json').write_text(json.dumps(cmd,indent=2))
        with (p/'console.log').open('w',encoding='utf-8') as log:r=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=300)
        result=dict(seed=seed,exit=r.returncode,complete=(p/'static.json').exists());results.append(result);print(json.dumps(result),flush=True)
    (OUT/'status.json').write_text(json.dumps(results,indent=2))
