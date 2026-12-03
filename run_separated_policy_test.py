from pathlib import Path
import sys,subprocess,json,concurrent.futures
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/separated_causal_v5'
def run(seed):
    p=OUT/'policy'/f'seed_{seed}';p.mkdir(parents=True,exist_ok=True)
    cmd=[sys.executable,'-u','-X','utf8','teleop_m1.py','--headless','--physical-grasp','--causal-calibration-only',
        '--separated-causal','--tool-tracking','geometry_velocity','--causal-configs','6','--causal-seed',str(seed),
        '--corrector-evaluate',str(OUT/'corrector'),'--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),
        '--causal-output',str(p),'--hold','0']
    (p/'command.json').write_text(json.dumps(cmd,indent=2))
    with (p/'console.log').open('w',encoding='utf-8') as log:r=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=900)
    result=dict(seed=seed,exit=r.returncode,complete=(p/'policy_rollouts.npz').exists());print(json.dumps(result),flush=True);return result
if __name__=='__main__':
    assert json.loads((OUT/'identification.json').read_text())['all_gates_pass']
    protocol=dict(seeds=[2006,2007,2008],configs_per_seed=6,frozen=True,object_contact=False,
        metric='actual root position minus ORIGINAL uncorrected reference; never corrected reference',
        benefit_gate='positive mean RMS reduction, no additional saturation, three-seed means reported; causal-vs-ordinary only positive if paired 95% interval excludes zero',
        arm_path_ablation='reference_only: zero joint-target innovations in the prior, same residual MLP and data budget',
        tool_measurement='PhysX fixed gripper body pose plus measured local 30mm task point, same definition as physical_grasp',
        task_gate='tool RMS must not worsen versus baseline to accept a new task baseline; root-only improvements reported separately',no_deployment=True)
    (OUT/'policy_protocol.json').write_text(json.dumps(protocol,indent=2))
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:results=list(pool.map(run,protocol['seeds']))
    (OUT/'policy_status.json').write_text(json.dumps(results,indent=2))
