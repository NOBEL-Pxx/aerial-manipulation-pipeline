"""Persist frozen predictions before the first refused PhysX step."""
import json,os,sys,time,subprocess,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT))
from build_stop_predictor import extract
OUT=ROOT/'results/stop_prospective_20261121'
BASE=ROOT/'results/braking_boundary_20261120'
SOURCE=BASE/'source'
MODEL=ROOT/'results/stop_predictor_v1_20261121'
def score():
    rows=[]
    for d in OUT.glob('entry*'):
        if not (d/'global_frames.jsonl').exists():continue
        actual=extract(d);pred=json.loads((d/'prediction_before_brake.json').read_text())
        logs=[json.loads(x) for x in (d/'global_frames.jsonl').read_text().splitlines()]
        first=next(r for r in logs if r['guard_wait']>0)
        assert pred['frame_before_step']+1==first['frame']
        row=dict(case=d.name,actual=actual,prediction=pred['prediction'],prediction_frame_verified=True)
        for method,key in [('physical','physical_predicts_no_contact'),('corrected','corrected_predicts_no_contact')]:
            clear=pred['prediction'][key]
            row[method+'_dangerous_false_clear']=bool(clear and actual['contacts']>0)
            row[method+'_conservative_contact_rejection']=bool(not clear and actual['contacts']==0)
        rows.append(row)
    (OUT/'score.json').write_text(json.dumps(rows,indent=2))
    (OUT/'metrics.json').write_text(json.dumps(dict(completed=len(rows),planned=8,
        **{key:sum(r[key] for r in rows) for key in ['physical_dangerous_false_clear','corrected_dangerous_false_clear',
            'physical_conservative_contact_rejection','corrected_conservative_contact_rejection']}),indent=2))
def main():
    OUT.mkdir(exist_ok=False)
    frozen=json.loads((MODEL/'FREEZE.json').read_text())
    assert hashlib.sha256((MODEL/'model.json').read_bytes()).hexdigest()==frozen['model_sha256']
    entry=(SOURCE/'teleop_m1.py').read_text(encoding='utf-8')
    old='                    requested = flight.ref.copy()'
    hook="""                    if caller.f_locals.get('guard_wait',0)==1:
                        from stop_envelope_v1 import save_before_step
                        save_before_step(ARGS.inspection,frame,position(),velocity(),flight.ref,
                            float(os.environ.get('WM_COMMAND_DELAY_S','0')),
                            caller.f_locals['barrier'],caller.f_globals['BARRIER_SCALE'])
"""
    assert entry.count(old)==1
    entry=entry.replace(old,hook+old)
    instrumented=OUT/'instrumented_entry.py';instrumented.write_text(entry,encoding='utf-8')
    cases=[dict(group=f'entry{seed}',seed=seed,barrier_distance=dist,speed=v,distance=d)
        for seed,dist in [(419,24.),(587,32.)] for v,d in [(.35,.425),(.35,.475),(.7,.675),(.7,.725)]]
    protocol=dict(schema='stop_prediction_prospective_v1',cases=cases,model_freeze=frozen,
        entry_sha256=hashlib.sha256(instrumented.read_bytes()).hexdigest(),
        jitter_m=6,delay_s=.2,dt=1/60,post_halt_steps=300,
        no_adaptation=True,known_eight='excluded from fitting and prospective counts',
        preregistered_outcomes=['false prediction of no contact','conservative rejection of no-contact case',
            'convergence classification','advance/return/time prediction error'],
        limitation='oracle stop-distance fixture; no operational perception or safety proof')
    (OUT/'PREREG.json').write_text(json.dumps(protocol,indent=2))
    base=json.loads((BASE/'v0.70_d0.70/config.json').read_text())
    for index,case in enumerate(cases):
        while True:
            tasks=subprocess.check_output(['powershell','-NoProfile','-Command',"@(Get-CimInstance Win32_Process | Where-Object {$_.Name -eq 'python.exe' -and $_.CommandLine -like '*envs*thesis*'}).Count"],text=True).strip()
            mem,util=map(float,subprocess.check_output(['nvidia-smi','--query-gpu=memory.used,utilization.gpu','--format=csv,noheader,nounits'],text=True).strip().split(','))
            if tasks=='0' and mem<2500 and util<40:break
            (OUT/'progress.json').write_text(json.dumps(dict(state='waiting_for_gpu',completed=index)))
            time.sleep(10)
        assert hashlib.sha256((ROOT/'stop_envelope_v1.py').read_bytes()).hexdigest()==frozen['source_sha256']
        d=OUT/f"{case['group']}_v{case['speed']:.2f}_d{case['distance']:.3f}";d.mkdir()
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')};env.update(base['environment'])
        env.update(WM_SEED=str(case['seed']),WM_JITTER='6',WM_BARRIER_DIST=str(case['barrier_distance']),
            WM_GUARD_SPEED_FACTOR=str(case['speed']/.5),WM_AUDIT_REFUSE_DISTANCE_M=str(case['distance']))
        args=base['command'][base['command'].index('--inspection'):].copy();args[1]=str(d)
        if index==7:args[args.index('--hold')+1]='900';args+=['--vehicle-shots',str(d/'vehicle_shots')]
        file=ROOT/'teleop_m1.py'
        code=f"import sys;sys.path.insert(0,{str(SOURCE)!r});sys.path.append({str(ROOT)!r});exec(compile(open({str(instrumented)!r},encoding='utf-8').read(),{str(file)!r},'exec'),{{'__name__':'__main__','__file__':{str(file)!r}}})"
        cmd=[sys.executable,'-u','-X','utf8','-c',code]+args
        (d/'config.json').write_text(json.dumps(dict(command=cmd,environment={k:v for k,v in env.items() if k.startswith('WM_')}),indent=2))
        print('START',d.name,flush=True)
        with (d/'stdout.log').open('w',encoding='utf-8') as out,(d/'stderr.log').open('w',encoding='utf-8') as err:
            p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=out,stderr=err,timeout=1800)
        (d/'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        if p.returncode:raise RuntimeError('Invalid run: '+d.name)
        score();print('DONE',d.name,flush=True)
    (OUT/'progress.json').write_text(json.dumps(dict(state='complete',completed=8)))
if __name__=='__main__':main()
