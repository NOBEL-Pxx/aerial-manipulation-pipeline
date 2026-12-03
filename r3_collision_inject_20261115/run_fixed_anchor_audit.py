"""Run original delay first, then matched fixed-anchor comparisons; no overwrites."""
import hashlib,json,os,shutil,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/fixed_anchor_audit_20261120'
CASES=[('delay02_original',0,.2),('moving_anchor',0,0.),
       ('fixed_anchor',1,0.),('fixed_anchor_delay02',1,.2)]
def main():
    OUT.mkdir(exist_ok=False)
    source=OUT/'source';source.mkdir()
    names=['teleop_m1.py','campus_inspection.py','collision_probe.py',
           'guarded_inspection.py','guarded_inspection_v2.py','guarded_inspection_select.py']
    hashes={}
    for name in names:
        shutil.copy2(ROOT/name,source/name)
        hashes[name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    protocol=dict(schema='fixed_stop_anchor_v1',cases=CASES,dt=1/60,
        wait_s=3.,settling_frames=300,hashes=hashes,
        fixed='latch first rejected measured position; remain stopped even if subsequent map query clears',
        delay='12-frame FIFO applied position reference; same as previous audit',
        criteria=dict(full_contact_frames=0,settling_end_speed_m_s=.02,
                      anchor_final_error_m=.05),
        limitations=['one seed','conditional map check','no invariant safety proof',
                     '5 second post-halt window, not indefinite hover guarantee'])
    (OUT/'PREREG.json').write_text(json.dumps(protocol,indent=2))
    config=json.loads((ROOT/'results/stop_margin_audit_20261119/delay02/config.json').read_text())
    for name,fixed,delay in CASES:
        directory=OUT/name;directory.mkdir()
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')}
        env.update(config['environment'])
        env.update(WM_FIXED_STOP_ANCHOR=str(fixed),WM_COMMAND_DELAY_S=str(delay))
        cmd=config['command'].copy();cmd[cmd.index('--inspection')+1]=str(directory)
        (directory/'config.json').write_text(json.dumps(dict(command=cmd,environment={k:v for k,v in env.items() if k.startswith('WM_')}),indent=2))
        print('START',name,flush=True)
        with (directory/'stdout.log').open('w',encoding='utf-8') as out,(directory/'stderr.log').open('w',encoding='utf-8') as err:
            p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=out,stderr=err,timeout=900)
        (directory/'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        print('DONE',name,p.returncode,flush=True)
        if p.returncode: raise RuntimeError('Invalid run; retain logs and stop')
if __name__=='__main__':main()
