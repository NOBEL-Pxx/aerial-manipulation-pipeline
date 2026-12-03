"""Fresh split after healthy-only amplitude pilot, no threshold/label changes."""
from pathlib import Path
import subprocess,sys,json,concurrent.futures
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'results/health_labeled_v2'
SPLITS=dict(train=[3306,3307,3308],validation=[3406,3407,3408],test=[3506,3507,3508,3509,3510,3511])
def run(name):
    p=OUT/name;p.mkdir(exist_ok=True)
    cmd=[sys.executable,'-u','-X','utf8','teleop_m1.py','--headless','--health-corpus','--health-seeds',','.join(map(str,SPLITS[name])),
        '--health-excitation-scale','.1','--physical-grasp','--causal-calibration-only','--tool-tracking','geometry_velocity',
        '--causal-output',str(p),'--follower-asset','assets/mounted_arl_so101_down_yaw_m90_candidate.usda','--hold','0']
    (p/'command.json').write_text(json.dumps(cmd,indent=2))
    with (p/'console.log').open('w',encoding='utf8') as log:r=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=1800)
    result=dict(split=name,exit=r.returncode,complete=all((p/f'seed_{s}/corpus.npz').exists() for s in SPLITS[name]));print(json.dumps(result),flush=True);return result
if __name__=='__main__':
    pilot=json.loads((ROOT/'results/health_excitation_pilot/selection.json').read_text());assert pilot['selected_scale']==.1
    OUT.mkdir(exist_ok=True);protocol=json.loads((ROOT/'results/health_labeled_v1/protocol.json').read_text())
    protocol.update(splits=SPLITS,revision='V2: independent healthy-only pilot reduced all known excitation amplitudes by0.1; unchanged fault severities and physical event bounds',
        excitation_scale=.1,pilot='results/health_excitation_pilot/selection.json',
        lead_eligibility='matched healthy rollout must never violate physical bounds; fault prefix must not violate them; otherwise no accepted lead statistic')
    path=OUT/'protocol.json'
    if path.exists():assert json.loads(path.read_text())==protocol
    else:path.write_text(json.dumps(protocol,indent=2))
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:rows=list(pool.map(run,SPLITS))
    (OUT/'status.json').write_text(json.dumps(rows,indent=2))
