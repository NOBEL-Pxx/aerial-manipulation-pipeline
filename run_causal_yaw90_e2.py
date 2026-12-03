"""Three independent seed runs; configuration-based train/test separation."""
from pathlib import Path
import concurrent.futures,json,subprocess,sys
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/causal_yaw90_e2'
PROTOCOL=dict(seeds=[1106,1107,1108],configs_per_seed=50,train_configs=list(range(40)),test_configs=list(range(40,50)),
    short_horizon_steps=8,long_horizon_steps=60,dt=1/60,step_joint_dose_rad=.05,
    trajectory='6 simultaneous 0.02 rad sine target commands; one requested joint clamped to baseline per counterfactual',
    contact=False,thrust_model='baseline010',mount_yaw_delta_deg=-90,
    model='context-conditioned signed FIR total response; CausalPhi node_clamp with independent PhysX pairs',
    engineering_gates=dict(short_pooled_R2_min=.95,long_step_pooled_R2_min=.90,trajectory_pooled_R2_min=.90,
        trajectory_position_MAE_m_max=.0005,trajectory_attitude_MAE_rad_max=.005,
        trajectory_position_max_m=.005,trajectory_attitude_max_rad=.03),
    note='gates apply to position and attitude separately, per seed; not a full direct-graph or actual-angle clamp claim')

def run(seed):
    out=OUT/f'seed_{seed}';out.mkdir(exist_ok=True)
    command=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless','--causal-e1',
        '--causal-configs','50','--causal-signed','--causal-long-horizon','60','--causal-trajectory-test',
        '--causal-seed',str(seed),'--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),
        '--causal-output',str(out),'--hold','0']
    (out/'command.json').write_text(json.dumps(command,ensure_ascii=False,indent=2),encoding='utf-8')
    with (out/'collection.log').open('w',encoding='utf-8') as log:
        result=subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=1800)
    required=['q_corpus.pt','aux_post.pt','long_steps.npz','trajectory_clamps.npz','schema.json']
    summary=dict(seed=seed,exit=result.returncode,files_complete=all((out/n).exists() for n in required))
    print(json.dumps(summary),flush=True)
    return summary

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'protocol.json').write_text(json.dumps(PROTOCOL,indent=2),encoding='utf-8')
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:results=list(pool.map(run,PROTOCOL['seeds']))
    (OUT/'collection_status.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
