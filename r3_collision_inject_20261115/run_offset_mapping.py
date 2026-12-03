import os,sys,json,subprocess,time,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OLD=ROOT/'results/contact_envelope_diag_v2_20261122'
OUT=ROOT/'results/contact_offset_mapping_20261122'
def main():
    OUT.mkdir(exist_ok=False)
    entry=(OLD/'instrumented_entry.py').read_text(encoding='utf-8')
    a='from contact_envelope_diagnostics import ContactEnvelopeDiagnostics';b='from contact_offset_mapping import ContactEnvelopeDiagnostics'
    assert entry.count(a)==1;entry=entry.replace(a,b)
    assert entry.count('contact_diag.finish()')==1
    entry=entry.replace('contact_diag.finish()','contact_diag.finish(simulation,scene)')
    file=OUT/'instrumented_entry.py';file.write_text(entry,encoding='utf-8')
    (OUT/'PREREG.json').write_text(json.dumps(dict(schema='contact_path_offset_mapping_v1',
        target='body collision box',intervention='marker contact offset AFTER scoring; restore and verify',
        unchanged='scored trajectory, gains, predictor, assets',entry_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),
        obstacle_offset='not queried by articulation view; leave unresolved'),indent=2))
    while True:
        mem,util=map(float,subprocess.check_output(['nvidia-smi','--query-gpu=memory.used,utilization.gpu','--format=csv,noheader,nounits'],text=True).strip().split(','))
        if mem<2500 and util<40:break
        (OUT/'status.json').write_text(json.dumps(dict(state='waiting_for_gpu')));time.sleep(10)
    d=OUT/'entry587_v0.70_d0.675';d.mkdir()
    cfg=json.loads((OLD/d.name/'config.json').read_text());args=cfg['command'][cfg['command'].index('--inspection'):].copy();args[1]=str(d)
    source=ROOT/'results/braking_boundary_20261120/source';rootfile=ROOT/'teleop_m1.py'
    code=f"import sys;sys.path.insert(0,{str(source)!r});sys.path.append({str(ROOT)!r});exec(compile(open({str(file)!r},encoding='utf-8').read(),{str(rootfile)!r},'exec'),{{'__name__':'__main__','__file__':{str(rootfile)!r}}})"
    env={k:v for k,v in os.environ.items() if not k.startswith('WM_')};env.update(cfg['environment'])
    cmd=[sys.executable,'-u','-X','utf8','-c',code]+args
    (d/'config.json').write_text(json.dumps(dict(command=cmd,environment=cfg['environment']),indent=2))
    (OUT/'status.json').write_text(json.dumps(dict(state='running')))
    with (d/'stdout.log').open('w',encoding='utf-8') as out,(d/'stderr.log').open('w',encoding='utf-8') as err:p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=out,stderr=err)
    (OUT/'status.json').write_text(json.dumps(dict(state='exited',exit_code=p.returncode)))
if __name__=='__main__':main()
