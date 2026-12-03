"""Calibrate on old boundary/refinement runs, audit known approaches separately."""
import json,hashlib,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT))
from stop_envelope_v1 import features,predict
OUT=ROOT/'results/stop_predictor_v1_20261121'
def extract(d):
    rows=[json.loads(x) for x in (d/'global_frames.jsonl').read_text().splitlines()]
    summary=json.loads((d/'summary.json').read_text());probe=json.loads((d/'contact_probe.json').read_text())
    cfg=json.loads((d/'config.json').read_text())['environment']
    i=next(i for i,r in enumerate(rows) if r['guard_wait']>0)
    anchor=np.asarray(rows[i]['requested_ref']);v=np.asarray(rows[i-1]['velocity'])
    b=next(e for e in summary['events'] if e['kind']=='ablate_box');center=np.array(b['barrier']);half=np.array(b['scale'])/2
    lo,hi=center-half,center+half
    normal=anchor-np.clip(anchor,lo,hi);gap=float(np.linalg.norm(normal));normal/=max(gap,1e-12)
    post=rows[i:];pos=np.array([r['position'] for r in post]);vel=np.array([r['velocity'] for r in post])
    forward=-(pos-anchor)@normal;peak=int(np.argmax(forward))
    errors=np.linalg.norm(pos-anchor,axis=1);speeds=np.linalg.norm(vel,axis=1)
    stable=(errors<=.05)&(speeds<=.02)
    permanent=np.logical_and.accumulate(stable[::-1])[::-1]
    hits=np.flatnonzero(permanent)
    delay=float(cfg.get('WM_COMMAND_DELAY_S',0))
    return dict(run=str(d),position=anchor.tolist(),velocity=v.tolist(),normal=normal.tolist(),
        box=[lo.tolist(),hi.tolist()],delay_s=delay,initial_gap_m=gap,
        max_forward_m=float(forward.max()),return_from_peak_m=float(forward[peak]-forward[peak:].min()),
        final_error_m=float(errors[-1]),final_speed_m_s=float(speeds[-1]),
        settling_time_s=float((hits[0]+1)/60) if len(hits) else None,
        settling_time_right_censored=not bool(len(hits)),contacts=probe['unique_contact_poll_frames'])
def main():
    OUT.mkdir(exist_ok=False)
    paths=[]
    for name in ['braking_boundary_20261120','braking_refinement_20261121']:
        base=ROOT/'results'/name
        cases=json.loads((base/'PREREG.json').read_text())['cases']
        paths += [base/f'v{v:.2f}_d{d:.2f}' for v,d in cases]
    paths += [ROOT/'results/fixed_anchor_audit_20261120'/n for n in ['fixed_anchor','fixed_anchor_delay02']]
    train=[extract(p) for p in paths]
    known=[extract(p.parent) for p in sorted((ROOT/'results/independent_braking_20261121').glob('*/global_frames.jsonl'))]
    # Contact truncates free stopping travel. Do not fit free-response envelopes
    # or post-impact convergence targets on these censored responses.
    free=[r for r in train if r['contacts']==0]
    X=[];Z=[];y=[]
    for r in free:
        x,z=features(np.array(r['velocity']),np.array(r['normal']),r['delay_s']);X.append(x);Z.append(z)
        vn=max(0.,-float(np.dot(r['velocity'],r['normal'])))
        y.append(r['max_forward_m']-(vn*r['delay_s']+vn*vn/3))
    X=np.array(X);Z=np.array(Z)
    fit=lambda a,b:np.linalg.solve(a.T@a+1e-5*np.eye(a.shape[1]),a.T@np.asarray(b)).tolist()
    m=dict(schema='stop_envelope_v1',training_runs=[r['run'] for r in train],
        training_count=len(train),uncensored_fit_count=len(free),
        residual_coef=fit(X,y),final_error_coef=fit(Z,[r['final_error_m'] for r in free]),
        final_speed_coef=fit(Z,[r['final_speed_m_s'] for r in free]),
        return_coef=fit(Z,[r['return_from_peak_m'] for r in free]),
        settling_time_coef=fit(np.array([features(np.array(r['velocity']),np.array(r['normal']),r['delay_s'])[1] for r in free if r['settling_time_s'] is not None]),
            [r['settling_time_s'] for r in free if r['settling_time_s'] is not None]),
        residual_risk_threshold_m=.2505,advance_calibration_margin_m=0.,
        physical=dict(deceleration_m_s2=1.5,reach_proxy_m=.2505),
        limitations=['small sample','mostly one heading and height','empirical calibration, no conformal guarantee',
            'contact responses censored and excluded from free-dynamics fit','risk threshold absorbs geometry/model error; not a measured body radius'])
    margins=[];risk=[]
    for r in train:
        pred=predict(r['position'],r['velocity'],r['box'],r['delay_s'],m)
        if r['contacts']:risk.append(r['initial_gap_m']-pred['corrected_advance_m'])
        else:margins.append(r['max_forward_m']-pred['corrected_advance_m'])
    m['residual_risk_threshold_m']=max([.2505]+risk)+.005
    m['advance_calibration_margin_m']=max([0.]+margins)+.005
    (OUT/'model.json').write_text(json.dumps(m,indent=2))
    (OUT/'training_features.json').write_text(json.dumps(train,indent=2))
    audit=[]
    for r in known:
        audit.append(dict(**r,prediction=predict(r['position'],r['velocity'],r['box'],r['delay_s'],m)))
    (OUT/'known_retrospective_audit.json').write_text(json.dumps(audit,indent=2))
    (OUT/'FREEZE.json').write_text(json.dumps(dict(model_sha256=hashlib.sha256((OUT/'model.json').read_bytes()).hexdigest(),
        source_sha256=hashlib.sha256((ROOT/'stop_envelope_v1.py').read_bytes()).hexdigest(),
        no_prospective_data_used=True,known_eight_episodes='retrospective only'),indent=2))
    print('training',len(train),'uncensored',len(free),'known audit',len(audit),'risk threshold',m['residual_risk_threshold_m'])
if __name__=='__main__':main()
