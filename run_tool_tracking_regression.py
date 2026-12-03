from pathlib import Path
import subprocess,sys,json,concurrent.futures
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/yaw90_kinematic_v3'
def run(seed):
    records=[]
    for mode,prefix in [('geometry','geometry'),('geometry_velocity','velocity'),('base_replay','base_replay')]:
        p=OUT/f'{prefix}_{seed}'
        if (p/'summary.json').exists():continue
        p.mkdir(exist_ok=True)
        command=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless','--physical-grasp',
            '--grasp-arm-motion',str(1+seed-1700),'--tool-tracking',mode,'--grasp-seed',str(seed),'--grasp-jitter','.003',
            '--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),
            '--grasp-output',str(p),'--hold','0']
        if mode=='base_replay':command+=['--tool-replay-path',str(OUT/f'geometry_{seed}/arm_motion_trace.npz')]
        (p/'command.json').write_text(json.dumps(command,indent=2,ensure_ascii=False),encoding='utf-8')
        with (p/'console.log').open('w',encoding='utf-8') as log:subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=600)
        s=json.loads((p/'summary.json').read_text()) if (p/'summary.json').exists() else {'error':'no summary'}
        records.append(s);print(json.dumps(dict(case_seed=seed,mode=mode,passed=s.get('combined_pass'),error=s.get('error'))),flush=True)
    return records
if __name__=='__main__':
    (OUT/'protocol.json').write_text(json.dumps(dict(seeds=[1700,1701,1702],modes=['legacy existing','geometry','geometry_velocity','base_replay'],
        task='same 20 s fixed world tool target and arm trajectories',acceptance=dict(tool_rms_mm=5,tool_peak_mm=10,tilt_deg=1.2,z_tracking_mm=5,saturation_pct=1),
        scope='local measured FK; no new causal or neural control; no gain changes'),indent=2),encoding='utf-8')
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:list(pool.map(run,[1701,1702]))
