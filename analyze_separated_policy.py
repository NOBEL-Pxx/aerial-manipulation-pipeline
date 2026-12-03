from pathlib import Path
import json,numpy as np
ROOT=Path(__file__).resolve().parent/'results/separated_causal_v5'
def analyze():
    variants=['baseline','ordinary','causal','shuffled','reference_only'];rows=[];curves={v:[] for v in variants}
    for seed in [2006,2007,2008]:
        p=ROOT/'policy'/f'seed_{seed}';z=np.load(p/'policy_rollouts.npz');original=z['baseline_input'][:,:,5:8]
        conditions=json.loads((p/'schema.json').read_text())['conditions']
        for i in range(len(original)):
            r=dict(seed=seed,config=i)
            for v in variants:
                a=z[v+'_post'][i];ap=z[v+'_applied'][i];error=a[:,:3]-original[i];curves[v].append(error)
                tool_error=z[v+'_tool'][i]-np.asarray(conditions[i]['tool_target'])
                r[v]=dict(rms_mm=float(np.sqrt(np.mean(np.sum(error**2,axis=1)))*1000),peak_mm=float(np.linalg.norm(error,axis=1).max()*1000),
                    tool_rms_mm=float(np.sqrt(np.mean(np.sum(tool_error**2,axis=1)))*1000),tool_peak_mm=float(np.linalg.norm(tool_error,axis=1).max()*1000),
                    altitude_peak_mm=float(abs(error[:,2]).max()*1000),tilt_peak_deg=float(np.linalg.norm(a[:,6:8],axis=1).max()*180/np.pi),
                    saturation_fraction=float(np.mean(np.any((ap[:,6:10]<.15)|(ap[:,6:10]>9),axis=1))),
                    scale_min=float(ap[:,5].min()),motor_min=float(ap[:,6:10].min()),motor_max=float(ap[:,6:10].max()))
            rows.append(r)
    summary={v:{k:float(np.mean([r[v][k] for r in rows])) for k in rows[0][v]} for v in variants}
    global_limits={v:{k:float((min if k in ['motor_min','scale_min'] else max)(r[v][k] for r in rows)) for k in ['peak_mm','tool_peak_mm','altitude_peak_mm','tilt_peak_deg','motor_min','motor_max','scale_min','saturation_fraction']} for v in variants}
    rng=np.random.default_rng(2106);differences=np.array([r['ordinary']['rms_mm']-r['causal']['rms_mm'] for r in rows])
    # Resample seed clusters then configurations, retaining paired variants.
    a=differences.reshape(3,6);boot=[]
    for _ in range(10000):
        sampled=rng.integers(0,3,3);boot.append(np.mean([a[s,rng.integers(0,6,6)].mean() for s in sampled]))
    ci=np.quantile(boot,[.025,.975]).tolist()
    reference_differences=np.array([r['reference_only']['rms_mm']-r['causal']['rms_mm'] for r in rows]).reshape(3,6)
    reference_boot=[]
    for _ in range(10000):
        sampled=rng.integers(0,3,3);reference_boot.append(np.mean([reference_differences[s,rng.integers(0,6,6)].mean() for s in sampled]))
    reference_ci=np.quantile(reference_boot,[.025,.975]).tolist()
    report=dict(summary=summary,summary_convention='mean of 18 per-configuration metrics; global_limits gives actual extrema',global_limits=global_limits,configurations=rows,causal_vs_ordinary_reduction_mm=float(differences.mean()),paired_hierarchical_95_interval_mm=ci,
        baseline_reduction_percent=100*(1-summary['causal']['rms_mm']/summary['baseline']['rms_mm']),
        identified_prior_vs_ordinary_supported=bool(ci[0]>0),
        arm_path_increment_mm=float(reference_differences.mean()),arm_path_increment_95_interval_mm=reference_ci,arm_path_increment_supported=bool(reference_ci[0]>0),
        action_gate_pass=bool(summary['causal']['rms_mm']<summary['baseline']['rms_mm'] and summary['causal']['saturation_fraction']<=summary['baseline']['saturation_fraction']),
        tool_non_degradation=bool(summary['causal']['tool_rms_mm']<=summary['baseline']['tool_rms_mm']),
        caveat='18 independent fresh configurations in 3 seeds; local free-space 1s preview action. Not contact grasp success or robust real-world safety.')
    (ROOT/'policy_results.json').write_text(json.dumps(report,indent=2))
    np.savez(ROOT/'policy_curves.npz',**{v:np.asarray(curves[v]) for v in variants})
    print(json.dumps({k:v for k,v in report.items() if k!='configurations'},indent=2),flush=True)
    return report
if __name__=='__main__':analyze()
