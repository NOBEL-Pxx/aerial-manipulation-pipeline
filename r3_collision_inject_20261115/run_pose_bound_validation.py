"""Frozen conditional pose support box; new seeds, no control action."""
import json,os,subprocess,sys,time,hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/pose_bound_validation_20261122'
SOURCE=ROOT/'results/braking_boundary_20261120/source'
def main():
    resume=OUT.exists()
    OUT.mkdir(exist_ok=resume)
    entry=(ROOT/'results/contact_envelope_diag_v2_20261122/instrumented_entry.py').read_text(encoding='utf-8')
    marker='                    requested = flight.ref.copy()'
    hook="""                    if caller.f_locals.get('guard_wait',0)==1:
                        from prebrake_pose_envelope import save
                        save(ARGS.inspection,frame,follower,position(),caller.f_locals['barrier'],caller.f_globals['BARRIER_SCALE'])
"""
    assert entry.count(marker)==1;entry=entry.replace(marker,hook+marker)
    entryfile=OUT/'instrumented_entry.py'
    if resume:
        assert entryfile.read_text(encoding='utf-8')==entry
    else:entryfile.write_text(entry,encoding='utf-8')
    cases=[(seed,dist,v,gap) for seed,dist in [(809,22.),(947,34.)] for v,gap in [(.35,.475),(.35,.6),(.7,.7),(.7,.8)]]
    protocol=dict(schema='conditional_pose_bound_shadow_v1',cases=cases,horizon_s=8,
        command_tilt_cap_rad=.2,tracking_allowance_rad=.035,yaw_allowance_rad=.05,
        angular_rate_term='abs(body omega0) times horizon',collision_allowance_m=.01,
        caution='allowances are hypotheses, not guarantees or resolved PhysX offsets; count pose-box violations separately',
        source_sha256=hashlib.sha256((ROOT/'prebrake_pose_envelope.py').read_bytes()).hexdigest(),
        diagnostics_sha256=hashlib.sha256((ROOT/'contact_envelope_diagnostics.py').read_bytes()).hexdigest(),
        decisions='shadow only; no controller changes')
    if resume:
        original=json.loads((OUT/'PREREG.json').read_text())
        amendment=json.loads((OUT/'SOURCE_AMENDMENT.json').read_text())
        assert protocol['source_sha256']==amendment['sha256']
        assert protocol['diagnostics_sha256']==original['diagnostics_sha256']
        assert [list(c) for c in cases]==original['cases']
        (OUT/'RESUME_20261203.json').write_text(json.dumps(dict(
            reason='prior runner no longer active; preserve existing episodes and original preregistration',
            module_sha256=protocol['source_sha256']),indent=2))
    else:(OUT/'PREREG.json').write_text(json.dumps(protocol,indent=2))
    base=json.loads((ROOT/'results/stop_prospective_20261121/entry587_v0.70_d0.725/config.json').read_text())
    for i,(seed,dist,v,gap) in enumerate(cases):
        name=f'entry{seed}_v{v:.2f}_d{gap:.3f}';out=OUT/name
        if out.exists():
            assert json.loads((out/'exit.json').read_text())['exit_code']==0
            assert (out/'global_frames.jsonl').exists() and (out/'contact_probe.json').exists()
            print('PRESERVED',name,flush=True)
            continue
        while True:
            mem,util=map(float,subprocess.check_output(['nvidia-smi','--query-gpu=memory.used,utilization.gpu','--format=csv,noheader,nounits'],text=True).strip().split(','))
            if mem<2500 and util<40:break
            (OUT/'status.json').write_text(json.dumps(dict(state='waiting_for_gpu',completed=i)));time.sleep(10)
        out.mkdir()
        env={k:v for k,v in os.environ.items() if not k.startswith('WM_')};env.update(base['environment'])
        env.update(WM_SEED=str(seed),WM_JITTER='6',WM_BARRIER_DIST=str(dist),WM_GUARD_SPEED_FACTOR=str(v/.5),WM_AUDIT_REFUSE_DISTANCE_M=str(gap))
        args=base['command'][base['command'].index('--inspection'):].copy();args[1]=str(out)
        args[args.index('--hold')+1]='900' if i==7 else '0'
        rootfile=ROOT/'teleop_m1.py'
        code=f"import sys;sys.path.insert(0,{str(SOURCE)!r});sys.path.append({str(ROOT)!r});exec(compile(open({str(entryfile)!r},encoding='utf-8').read(),{str(rootfile)!r},'exec'),{{'__name__':'__main__','__file__':{str(rootfile)!r}}})"
        cmd=[sys.executable,'-u','-X','utf8','-c',code]+args
        (out/'config.json').write_text(json.dumps(dict(command=cmd,environment={k:v for k,v in env.items() if k.startswith('WM_')}),indent=2))
        (OUT/'status.json').write_text(json.dumps(dict(state='running',active=name,completed=i)))
        with (out/'stdout.log').open('w',encoding='utf-8') as stdout,(out/'stderr.log').open('w',encoding='utf-8') as stderr:p=subprocess.run(cmd,cwd=ROOT,env=env,stdout=stdout,stderr=stderr,timeout=1800)
        (out/'exit.json').write_text(json.dumps(dict(exit_code=p.returncode)))
        if p.returncode or not (out/'pose_prediction_before_brake.json').exists():raise RuntimeError('Incomplete: '+name)
        subprocess.run([sys.executable,'-X','utf8',str(ROOT/'r3_collision_inject_20261115/score_pose_bound_validation.py')],cwd=ROOT,check=True,stdout=subprocess.DEVNULL)
        print('DONE',name,flush=True)
    (OUT/'status.json').write_text(json.dumps(dict(state='complete',completed=8)))
if __name__=='__main__':main()
