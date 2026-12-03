"""Wait without interrupting other work, then open one frozen-source visual repeat."""
import hashlib,json,os,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
BASE=ROOT/'results/braking_boundary_20261120'
OUT=BASE/'visual_v070_d070'
def main():
    OUT.mkdir(exist_ok=False)
    (OUT/'status.json').write_text(json.dumps(dict(state='waiting_for_gpu',case='v0.70_d0.70')))
    while True:
        others=subprocess.check_output(['powershell','-NoProfile','-Command',
            "@(Get-CimInstance Win32_Process | Where-Object {$_.Name -eq 'python.exe' -and $_.CommandLine -like '*envs*thesis*'}).Count"],text=True).strip()
        gpu=subprocess.check_output(['nvidia-smi','--query-gpu=memory.used,utilization.gpu','--format=csv,noheader,nounits'],text=True)
        memory,util=map(float,gpu.strip().split(','))
        if others=='0' and memory<2500 and util<40:break
        time.sleep(10)
    protocol=json.loads((BASE/'PREREG.json').read_text())
    assert hashlib.sha256((ROOT/'teleop_m1.py').read_bytes()).hexdigest()==protocol['source_hashes']['teleop_m1.py']
    config=json.loads((BASE/'v0.70_d0.70/config.json').read_text())
    source=BASE/'source'
    # Preserve PROJECT paths in the entry script, but resolve all audited imports
    # from the immutable snapshot, including the subsequently edited selector.
    code=f"import sys,runpy;sys.path.insert(0,{str(source)!r});runpy.run_path({str(ROOT/'teleop_m1.py')!r},run_name='__main__')"
    original=config['command']
    args=original[original.index('--inspection'):].copy()
    args[args.index('--inspection')+1]=str(OUT)
    args[args.index('--hold')+1]='900'
    args.extend(['--vehicle-shots',str(OUT/'vehicle_shots')])
    cmd=[sys.executable,'-u','-X','utf8','-c',code]+args
    env={k:v for k,v in os.environ.items() if not k.startswith('WM_')};env.update(config['environment'])
    (OUT/'config.json').write_text(json.dumps(dict(command=cmd,environment=config['environment']),indent=2))
    (OUT/'status.json').write_text(json.dumps(dict(state='running')))
    with (OUT/'stdout.log').open('w',encoding='utf-8') as out,(OUT/'stderr.log').open('w',encoding='utf-8') as err:
        p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=out,stderr=err)
    (OUT/'status.json').write_text(json.dumps(dict(state='exited',exit_code=p.returncode)))
if __name__=='__main__':main()
