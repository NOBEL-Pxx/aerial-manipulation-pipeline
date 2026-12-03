import json,os,sys,subprocess,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
BASE=ROOT/'results/stop_prospective_20261121'
SOURCE=ROOT/'results/braking_boundary_20261120/source'
OUT=ROOT/'results/contact_envelope_diag_v2_20261122'
def main():
    OUT.mkdir(exist_ok=False)
    entry=(BASE/'instrumented_entry.py').read_text(encoding='utf-8')
    old='            def position():\n'
    new="""            from contact_envelope_diagnostics import ContactEnvelopeDiagnostics
            contact_diag=ContactEnvelopeDiagnostics(simulation.stage,follower,ARGS.inspection)
"""+old
    assert entry.count(old)==1;entry=entry.replace(old,new)
    old='                publish_leader(leader.data.joint_pos.torch[0,leader_ids].cpu().numpy())'
    # Only the inspection tick occurrence is adjacent to physics_step(sim_source.read()).
    target='                physics_step(sim_source.read())\n                contact_probe.poll(frame=frame, pos=position())'
    assert entry.count(target)==1
    entry=entry.replace(target,'                contact_diag.frame=int(frame+1)\n'+target)
    old='                contact_probe.poll(frame=frame, pos=position())'
    assert entry.count(old)==1;entry=entry.replace(old,old+'\n                contact_diag.after_step(frame)')
    old='                probe_out = contact_probe.write()'
    assert entry.count(old)==1;entry=entry.replace(old,old+'\n                contact_diag.finish()')
    file=OUT/'instrumented_entry.py';file.write_text(entry,encoding='utf-8')
    names=['entry587_v0.70_d0.675']
    (OUT/'PREREG.json').write_text(json.dumps(dict(cases=names,entry_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
        module_sha256=hashlib.sha256((ROOT/'contact_envelope_diagnostics.py').read_bytes()).hexdigest(),
        changes='contact subscription, read-only state/collider attributes incl cube vertices; no gain, contact offset or asset changes',
        baseline='frozen prospective failure plus farther no-contact control'),indent=2))
    for i,name in enumerate(names):
        out=OUT/name;out.mkdir()
        cfg=json.loads((BASE/name/'config.json').read_text());args=cfg['command'][cfg['command'].index('--inspection'):].copy()
        args[1]=str(out);args[args.index('--hold')+1]='900'
        args+=['--vehicle-shots',str(out/'vehicle_shots')]
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')};env.update(cfg['environment'])
        entryname=ROOT/'teleop_m1.py'
        code=f"import sys;sys.path.insert(0,{str(SOURCE)!r});sys.path.append({str(ROOT)!r});exec(compile(open({str(file)!r},encoding='utf-8').read(),{str(entryname)!r},'exec'),{{'__name__':'__main__','__file__':{str(entryname)!r}}})"
        cmd=[sys.executable,'-u','-X','utf8','-c',code]+args
        (out/'config.json').write_text(json.dumps(dict(command=cmd,environment=cfg['environment']),indent=2))
        print('START',name,flush=True)
        with (out/'stdout.log').open('w',encoding='utf-8') as stdout,(out/'stderr.log').open('w',encoding='utf-8') as stderr:
            p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=stdout,stderr=stderr,timeout=1800)
        print('DONE',name,p.returncode,flush=True)
        if p.returncode:raise RuntimeError('Inspect logs')
if __name__=='__main__':main()
