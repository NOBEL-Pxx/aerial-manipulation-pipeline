from pathlib import Path
import json,numpy as np
from gripper_metrology import rotation
from tool_kinematics import features,evaluate
ROOT=Path(__file__).resolve().parent;BASE=ROOT/'results/yaw90_motion_v2';OUT=ROOT/'results/yaw90_kinematic_v3'
def load(seed):
    p=BASE/f'demonstrations/seed_{seed}';d=np.load(p/'demonstration.npz');a=np.load(p/'arm_motion_trace.npz')['data'];obs=d['observation'];cmd=d['action']
    start=min(range(1800,3000),key=lambda i:abs(cmd[i+100:i+110,4:9]-a[100:110,1:6]).mean())
    # Tool trace is step-end; next observation contains that physical pose.
    o=obs[start+1:start+len(a)+1];R=np.array([rotation(q) for q in o[:,3:7]])
    offset=np.einsum('nij,nj->ni',R.transpose(0,2,1),a[:,6:9]-o[:,:3])
    return o,R,offset,a
def main():
    OUT.mkdir(exist_ok=True)
    train=[load(s) for s in range(1700,1708)];q=np.concatenate([x[0][:,13:18] for x in train]);r=np.concatenate([x[2] for x in train]);center=q.mean(0)
    w=np.linalg.lstsq(features(q-center),r,rcond=1e-10)[0]
    reports=[]
    for seed in [1708,1709,1710,1711]:
        o,R,actual,a=load(seed);pred=evaluate(o[:,13:18],center,w)
        reports.append(dict(seed=seed,fk_rms_mm=float(np.sqrt(np.mean(np.sum((pred-actual)**2,axis=1)))*1000),fk_peak_mm=float(np.linalg.norm(pred-actual,axis=1).max()*1000)))
    assert max(x['fk_peak_mm'] for x in reports)<.1,'FK validation failed'
    np.savez(OUT/'fk_model.npz',center=center,weights=w,q_min=q.min(0),q_max=q.max(0))
    decompositions=[]
    for seed in [1700,1701,1702]:
        o,R,actual,a=load(seed);pred=evaluate(o[:,13:18],center,w);s=json.loads((BASE/f'demonstrations/seed_{seed}/summary.json').read_text());target=np.array(s['initial_object'])-.2*np.array(s['approach_direction_world'])
        # Exact vector identity; components are correlated, not additive RMS percentages.
        translation=o[:,:3]-a[:,12:15]
        attitude=np.einsum('nij,nj->ni',R,pred)-pred
        geometry=np.einsum('nij,nj->ni',R,actual-pred)
        reference=a[:,12:15]+pred-target
        total=a[:,6:9]-target
        closure=float(abs(total-translation-attitude-geometry-reference).max())
        assert closure<1e-7
        decompositions.append(dict(seed=seed,identity_error_m=closure,**{name:float(np.sqrt(np.mean(np.sum(v*v,axis=1)))*1000) for name,v in [('total_rms_mm',total),('translation_tracking_rms_mm',translation),('attitude_rms_mm',attitude),('fk_error_rms_mm',geometry),('reference_geometry_residual_rms_mm',reference)]}))
    (OUT/'decomposition.json').write_text(json.dumps(dict(fk_validation=reports,decomposition=decompositions,scope='local measured polynomial FK, not a full-range kinematic model'),indent=2),encoding='utf-8');print(json.dumps(decompositions))
if __name__=='__main__':main()
