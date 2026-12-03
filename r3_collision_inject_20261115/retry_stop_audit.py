import json, os, subprocess, sys
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
base=ROOT/'results/stop_margin_audit_20261119'
name=sys.argv[1] if len(sys.argv)>1 else 'delay02_retry'
config=json.loads((base/'delay02/config.json').read_text())
out=base/name
out.mkdir(exist_ok=False)
command=config['command']
command[command.index('--inspection')+1]=str(out)
if len(sys.argv)>2:
    command[command.index('--hold')+1]=sys.argv[2]
    command.extend(['--vehicle-shots',str(out/'vehicle_shots')])
env={k:v for k,v in os.environ.items() if not k.startswith('WM_')}
env.update(config['environment'])
(out/'config.json').write_text(json.dumps(dict(command=command,environment=config['environment']),indent=2))
with (out/'stdout.log').open('w',encoding='utf-8') as stdout,(out/'stderr.log').open('w',encoding='utf-8') as stderr:
    p=subprocess.run(command,cwd=ROOT,env=env,stdout=stdout,stderr=stderr)
print(p.returncode)
