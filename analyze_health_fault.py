"""Held-out fault evaluation; thresholds use healthy validation only."""
from pathlib import Path
from collections import deque
import json,time,numpy as np
from run_health_fault_corpus import SPLITS

ROOT=Path(__file__).resolve().parent/'results/health_labeled_v1'
SS=np.array([.01]*3+[.1]*3+[.05]*3+[.2]*3)
US=np.array([.05]*5+[.01]*3+[.1]*3+[.04]*3+[.006]*3)
CASES=['normal','gain080','gain060']

class Spectrum:
    def __init__(self):
        self.rows=deque();self.xx=np.zeros((30,30));self.xy=np.zeros((30,12))
    def update(self,pre,u,post):
        start=time.perf_counter_ns();x=np.r_[pre/SS,u/US,1.];y=post/SS
        if len(self.rows)==60:
            a,b=self.rows.popleft();self.xx-=np.outer(a,a);self.xy-=np.outer(a,b)
        self.rows.append((x,y));self.xx+=np.outer(x,x);self.xy+=np.outer(x,y)
        value=np.nan;eligible=False;rank=0;needed=0
        if len(self.rows)==60:
            penalty=np.eye(30)*1e-4;penalty[-1,-1]=1e-8
            W=np.linalg.solve(self.xx+penalty,self.xy);value=float(abs(np.linalg.eigvals(W[:12])).max())
            X=np.array([r[0] for r in self.rows]);active=X[:,:-1].std(0)>1e-5
            design=np.c_[X[:,:-1][:,active],np.ones(60)];rank=int(np.linalg.matrix_rank(design,tol=1e-5));needed=int(active.sum()+1)
            eligible=rank==needed and active[:12].sum()>=6
        return value,eligible,rank,needed,(time.perf_counter_ns()-start)/1e6

def load(split,seed):
    p=ROOT/split/f'seed_{seed}'
    return np.load(p/'corpus.npz'),json.loads((p/'schema.json').read_text())

def y_value(z,case):
    return z[case+'_post'][:,[3,4,5,9,10,11]]-z[case+'_pre'][:,[3,4,5,9,10,11]]

def sustained(mask,n=3):
    a=np.zeros(len(mask),bool);count=0
    for i,v in enumerate(mask):
        count=count+1 if v else 0;a[i]=count>=n
    return a

def wilson(k,n):
    if n==0:return None
    z=1.959963984540054;mid=(k/n+z*z/(2*n))/(1+z*z/n);half=z*np.sqrt(k/n*(1-k/n)/n+z*z/(4*n*n))/(1+z*z/n)
    return [float(max(0,mid-half)),float(min(1,mid+half))]

def main():
    if (ROOT/'evaluation.json').exists():raise RuntimeError('Refusing overwrite evaluation')
    X=[];Y=[]
    for s in SPLITS['train']:
        z,_=load('train',s);X.append(z['normal_features']);Y.append(y_value(z,'normal'))
    X=np.concatenate(X);Y=np.concatenate(Y);mu=X.mean(0);sd=X.std(0).clip(1e-8);ys=Y.std(0).clip(1e-6)
    tx=np.c_[(X-mu)/sd,np.ones(len(X))];ty=Y/ys
    candidates=[]
    for ridge in [1e-6,1e-4,.01,.1]:
        W=np.linalg.solve(tx.T@tx+ridge*len(tx)*np.eye(tx.shape[1]),tx.T@ty)
        errors=[]
        for s in SPLITS['validation']:
            z,_=load('validation',s);vx=np.c_[(z['normal_features']-mu)/sd,np.ones(len(z['normal_features']))]
            errors.append(np.mean((vx@W-y_value(z,'normal')/ys)**2))
        candidates.append((float(np.mean(errors)),ridge,W))
    _,ridge,W=min(candidates,key=lambda row:row[0]);error_sd=((tx@W)*ys-Y).std(0).clip(1e-6)
    np.savez(ROOT/'healthy_reference.npz',W=W,mu=mu,sd=sd,ys=ys,error_sd=error_sd)
    scores={};schemas={};benchmark=[]
    def compute_scores(split,seeds):
        for seed in seeds:
            z,schema=load(split,seed);schemas[seed]=schema
            assert schema['null_repeat_max']<=1e-7
            for case in CASES:
                pre=z[case+'_pre'];post=z[case+'_post'];u=z[case+'_input'];features=z[case+'_features'];n=len(pre)
                spectrum=Spectrum();rows=np.array([spectrum.update(a,b,c) for a,b,c in zip(pre,u,post)])
                fx=np.c_[(features-mu)/sd,np.ones(n)];err=((fx@W)*ys-y_value(z,case))/error_sd
                instantaneous=np.mean(err**2,axis=1);innovation=np.full(n,np.nan)
                if n>=60:innovation[59:]=np.sqrt(np.convolve(instantaneous,np.ones(60)/60,mode='valid'))
                score=dict(rho=rows[:,0],rho_eligible=rows[:,1].astype(bool),rank=rows[:,2],needed=rows[:,3],latency_ms=rows[:,4],innovation=innovation,
                    innovation_eligible=np.isfinite(innovation))
                scores[(split,seed,case)]=score
                np.savez(ROOT/split/f'seed_{seed}'/(case+'_scores.npz'),**score)
                benchmark.extend(rows[59:,4].tolist())
    # Test outcomes are not even scored until the healthy thresholds are saved.
    for split in ['train','validation']:compute_scores(split,SPLITS[split])
    # Freeze thresholds with healthy validation only; no fault/test scores enter.
    thresholds={}
    for detector in ['rho','innovation']:
        peaks=[]
        for seed in SPLITS['validation']:
            sc=scores['validation',seed,'normal'];eligible=sc[detector+'_eligible']
            if eligible.any():peaks.append(float(np.max(sc[detector][eligible])))
        thresholds[detector]=max(peaks) if len(peaks)==len(SPLITS['validation']) else None
    (ROOT/'frozen_thresholds.json').write_text(json.dumps(dict(thresholds=thresholds,ridge=ridge,source='healthy validation episode maxima only'),indent=2))
    compute_scores('test',SPLITS['test'])
    rows=[]
    for seed in SPLITS['test']:
        z,schema=load('test',seed)
        # Injection starts at a pre-step command time; an alarm observes the
        # post-step state one DT later. Use the applied grid time, not the
        # continuous design onset, and never time-stamp a post observation early.
        scheduled_onset=schema['onset_s'];onset=float(np.ceil(scheduled_onset*60-1e-10)/60)
        normal_pos=np.linalg.norm(z['normal_post'][:,:3]-z['normal_input'][:,5:8],axis=1)
        normal_tilt=np.linalg.norm(z['normal_post'][:,6:8],axis=1);normal_rate=np.linalg.norm(z['normal_post'][:,9:12],axis=1)
        matched_normal_breach=bool(sustained((normal_pos>.02)|(normal_tilt>.08)|(normal_rate>.3),12).any())
        for case in CASES:
            n=len(z[case+'_pre']);pre_t=np.arange(n)/60;t=(np.arange(n)+1)/60;sc=scores['test',seed,case]
            error=np.linalg.norm(z[case+'_post'][:,:3]-z[case+'_input'][:,5:8],axis=1)
            tilt=np.linalg.norm(z[case+'_post'][:,6:8],axis=1);rate=np.linalg.norm(z[case+'_post'][:,9:12],axis=1)
            violation=(error>.02)|(tilt>.08)|(rate>.3)
            confirmed=sustained(violation,12)
            physical_edges=confirmed & ~np.r_[False,confirmed[:-1]]
            events=np.flatnonzero(physical_edges & ((t-11/60)>onset))
            event_time=float((events[0]-11+1)/60) if len(events) else None
            for detector in ['rho','innovation']:
                eligible=sc[detector+'_eligible'];threshold=thresholds[detector]
                alarm=sustained(eligible & (sc[detector]>threshold),3) if threshold is not None else np.zeros(n,bool)
                edges=alarm & ~np.r_[False,alarm[:-1]]
                after=np.flatnonzero(edges & (pre_t>=onset));alarm_time=float(t[after[0]]) if len(after) else None
                lead=event_time-alarm_time if event_time is not None and alarm_time is not None else None
                lead_eligible=not matched_normal_breach and not bool(confirmed[pre_t<onset].any())
                rows.append(dict(seed=seed,case=case,detector=detector,fault_present=case!='normal',n_frames=n,
                    onset_s=onset if case!='normal' else None,scheduled_onset_s=scheduled_onset if case!='normal' else None,
                    eligible_fraction=float(eligible[59:].mean()) if n>=60 else 0,
                    alarm_any=bool(alarm.any()),prefault_alarm=bool(alarm[pre_t<onset].any()),
                    healthy_window_false_fraction=float(alarm[59:].mean()) if case=='normal' else None,
                    healthy_eligible_false_fraction=float(alarm[eligible].mean()) if case=='normal' and eligible.any() else None,
                    new_alarm_after_fault=bool(len(after)) if case!='normal' else None,
                    detection_delay_s=alarm_time-onset if case!='normal' and alarm_time is not None else None,
                    performance_event_s=event_time,alarm_time_s=alarm_time,raw_performance_lead_s=lead if case!='normal' else None,
                    performance_lead_s=lead if case!='normal' and lead_eligible else None,
                    performance_lead_eligible=lead_eligible,matched_normal_performance_breach=matched_normal_breach,
                    performance_breach_prefault=bool(confirmed[pre_t<onset].any()),
                    performance_peak_m=float(error.max()),tilt_peak_deg=float(tilt.max()*180/np.pi),
                    true_effectiveness=.8 if case=='gain080' else .6 if case=='gain060' else 1.,
                    aborted=bool(schema['aborted'][CASES.index(case)+1 if case!='normal' else 0])))
    results={}
    for detector in ['rho','innovation']:
        rs=[r for r in rows if r['detector']==detector];healthy=[r for r in rs if not r['fault_present']];fault=[r for r in rs if r['fault_present']]
        false=sum(r['alarm_any'] for r in healthy);detected=sum(r['new_alarm_after_fault'] for r in fault)
        delay=[r['detection_delay_s'] for r in fault if r['detection_delay_s'] is not None]
        lead=[r['performance_lead_s'] for r in fault if r['performance_lead_s'] is not None]
        results[detector]=dict(threshold=thresholds[detector],healthy_episodes=len(healthy),false_alarm_episodes=false,
            episode_FPR=false/len(healthy),FPR_Wilson95=wilson(false,len(healthy)),fault_episodes=len(fault),detected_new_alarm_episodes=detected,
            fault_detection_rate=detected/len(fault),detection_Wilson95=wilson(detected,len(fault)),
            median_delay_s=float(np.median(delay)) if delay else None,
            performance_events=sum(r['performance_event_s'] is not None for r in fault),
            matched_event_and_alarm_count=len(lead),median_performance_lead_s=float(np.median(lead)) if lead else None,
            lead_eligible_fault_episodes=sum(r['performance_lead_eligible'] for r in fault),
            positive_lead_episodes=sum(v>0 for v in lead),negative_or_zero_lead_episodes=sum(v<=0 for v in lead),
            minimum_performance_lead_s=float(min(lead)) if lead else None,maximum_performance_lead_s=float(max(lead)) if lead else None,
            eligible_fraction=float(np.mean([r['eligible_fraction'] for r in rs])),
            healthy_window_FPR=float(np.mean([r['healthy_window_false_fraction'] for r in healthy])),
            prefault_alarm_fraction=float(np.mean([r['prefault_alarm'] for r in fault])),
            by_severity={case:dict(n=sum(r['case']==case for r in fault),detected=sum(r['new_alarm_after_fault'] for r in fault if r['case']==case)) for case in ['gain080','gain060']})
        results[detector]['gate_pass']=results[detector]['episode_FPR']<=.1 and results[detector]['fault_detection_rate']>=.8 and results[detector]['eligible_fraction']>=.8
    report=dict(detectors=results,episodes=rows,normal_model_ridge=ridge,CPU_window_p99_ms=float(np.percentile(benchmark,99)),
        matching_null_max=max(s['null_repeat_max'] for s in schemas.values()),
        single_controller_ast=len(set(s['controller_ast_sha256'] for s in schemas.values()))==1,
        single_asset=len(set(s['asset_sha256'] for s in schemas.values()))==1,
        single_A=all(s['A']==next(iter(schemas.values()))['A'] for s in schemas.values()),
        deployment=False,limitation='pilot confidence intervals wide; fault schedule labels actuator efficacy, not instability. Positive lead is relative to sustained physical performance breach, not anticipating abrupt unknown fault.')
    (ROOT/'evaluation.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='episodes'},indent=2))
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--root',default=str(ROOT));args=parser.parse_args();ROOT=Path(args.root)
    SPLITS=json.loads((ROOT/'protocol.json').read_text())['splits']
    main()
