"""Separate visual repeat, excluded from the four primary audit runs."""
import json,os,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
base=ROOT/'results/fixed_anchor_audit_20261120'
config=json.loads((base/'fixed_anchor_delay02/config.json').read_text())
out=base/'visual_fixed_delay02';out.mkdir(exist_ok=False)
cmd=config['command'].copy()
cmd[cmd.index('--inspection')+1]=str(out)
cmd[cmd.index('--hold')+1]='900'
cmd.extend(['--vehicle-shots',str(out/'vehicle_shots')])
env={k:v for k,v in os.environ.items() if not k.startswith('WM_')}
env.update(config['environment'])
(out/'config.json').write_text(json.dumps(dict(command=cmd,environment=config['environment']),indent=2))
with (out/'stdout.log').open('w',encoding='utf-8') as stdout,(out/'stderr.log').open('w',encoding='utf-8') as stderr:
    p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=stdout,stderr=stderr)
print(p.returncode)
