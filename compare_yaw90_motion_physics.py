"""Matched physical ablation, bounded pre-contact feedforward only."""
from pathlib import Path
import concurrent.futures,subprocess,json,sys
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/yaw90_motion_v2/physical_ab'
def run(job):
    seed,mode=job;family=1+(seed-1700)%3;p=OUT/f'{mode}_{seed}';p.mkdir(parents=True,exist_ok=True)
    command=[sys.executable,'-u','-X','utf8',str(ROOT/'teleop_m1.py'),'--headless','--physical-grasp',
       '--grasp-arm-motion',str(family),'--grasp-causal-motion',mode,'--grasp-seed',str(seed),'--grasp-jitter','.003',
       '--follower-asset',str(ROOT/'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'),'--grasp-output',str(p),'--hold','0']
    (p/'command.json').write_text(json.dumps(command,indent=2,ensure_ascii=False),encoding='utf-8')
    with (p/'console.log').open('w',encoding='utf-8') as log:subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=600)
    s=json.loads((p/'summary.json').read_text()) if (p/'summary.json').exists() else {'error':'no summary'}
    print(json.dumps(dict(mode=mode,case_seed=seed,**s)),flush=True);return s
if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'protocol.json').write_text(json.dumps(dict(seeds=[1700,1701,1702],modes=['off (existing paired demonstrations)','causal','shuffled'],
       correction_cap_m=.0005,scope='bounded FIR-derived causal feedforward, NOT trained neural policy deployment',
       primary='RMS/peak tool error relative to the SAME fixed standoff target during 20 s arm motion',
       caveats=['3 matched contexts only','same frequencies as task demonstrations','no control gain changes']),indent=2),encoding='utf-8')
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:rows=list(pool.map(run,[(s,m) for s in [1700,1701,1702] for m in ['causal','shuffled']]))
    (OUT/'results.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
