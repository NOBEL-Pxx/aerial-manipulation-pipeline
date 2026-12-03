"""Fit only on training configurations, test independent intervention paths."""
from pathlib import Path
import json,numpy as np
from analyze_matched_tracking import score
ROOT=Path(__file__).resolve().parent/'results/separated_causal_v5'
SEEDS=[1906,1907,1908]

def rollout(W,sx,su,initial,u):
    current=initial/sx;values=[]
    for t in range(u.shape[1]):
        current=np.c_[current,u[:,t]/su]@W;values.append(current*sx)
    return np.stack(values,axis=1)

def verify_native_operator(W,sx,su,u,factual_pre,factual_input,factual_post,prediction):
    import torch,importlib.util,hashlib
    from analyze_causal_yaw90_e2 import Identity
    torch.set_num_threads(2)
    path=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\module5_manipulation.py')
    spec=importlib.util.spec_from_file_location('separated_phi',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    T=8;D=1+33+T*11+T*33;start=1+33+T*11;G=torch.zeros(D,D,dtype=torch.float64)
    for t in range(T):
        ui=34+t*11;si=start+t*33;previous=1 if t==0 else si-33
        G[0,ui:ui+11]=torch.from_numpy(u[t]/su)
        G[ui:ui+11,si:si+33]=torch.from_numpy(W[33:]);G[previous:previous+33,si:si+33]=torch.from_numpy(W[:33])
    factual=np.r_[0.,factual_pre/sx,(factual_input[:T]/su).reshape(-1),(factual_post[:T]/sx).reshape(-1)]
    cf,_,_,_=module.unified_pulse_space_manipulation(torch.from_numpy(factual).reshape(1,1,D,1),Identity(),G,
        mode='node_clamp',clamp_node=0,clamp_val=torch.tensor([1.],dtype=torch.float64),lock_non_descendants=False)
    delta=cf.numpy().reshape(-1)[start:].reshape(T,33)*sx-factual_post[:T]
    return dict(max_error=float(abs(delta-prediction[:T]).max()),upstream_sha256=hashlib.sha256(path.read_bytes()).hexdigest())

def evaluate(seed):
    p=ROOT/f'seed_{seed}';z=np.load(p/'factorial.npz')
    # [configuration, joint, branch, frame, channel]. Preserve whole configurations.
    x=z['pre'][:,:,1:]-z['pre'][:,:,:1];y=z['post'][:,:,1:]-z['post'][:,:,:1];u=z['input'][:,:,1:]-z['input'][:,:,:1]
    px=z['probe_pre']-z['pre'][:,0,:1];py=z['probe_post']-z['post'][:,0,:1];pu=z['probe_input']-z['input'][:,0,:1]
    def flat(a,lo,hi):return a[lo:hi].reshape(-1,60,a.shape[-1])
    tx=np.concatenate([flat(x,0,18),px[:18].reshape(-1,60,33)])
    ty=np.concatenate([flat(y,0,18),py[:18].reshape(-1,60,33)])
    tu=np.concatenate([flat(u,0,18),pu[:18].reshape(-1,60,11)])
    sx=tx.std((0,1)).clip(1e-8);su=tu.std((0,1)).clip(1e-8)
    X=np.concatenate([tx/sx,tu/su],axis=-1).reshape(-1,44);Y=(ty/sx).reshape(-1,33)
    val_u=flat(u,18,24);val_x=flat(x,18,24);val_y=flat(y,18,24)
    candidates=[]
    for ridge in [1e-8,1e-6,1e-4,.01,.1]:
        W=np.linalg.solve(X.T@X+ridge*len(X)*np.eye(44),X.T@Y)
        pred=rollout(W,sx,su,val_x[:,0],val_u)
        loss=np.mean(((pred[:,:,:3]-val_y[:,:,:3])/.001)**2)+np.mean(((pred[:,:,6:9]-val_y[:,:,6:9])/.01)**2)
        candidates.append((float(loss),ridge,W))
    _,ridge,W=min(candidates,key=lambda row:row[0])
    prediction=rollout(W,sx,su,flat(x,24,30)[:,0],flat(u,24,30)).reshape(6,5,3,60,33)
    truth=y[24:30];metrics={};gates=[]
    for j,name in enumerate(['direct','reference','total']):
        pp=prediction[:,:,j].reshape(-1,60,33);yy=truth[:,:,j].reshape(-1,60,33)
        metrics[name]=dict(position=score(pp[:,:,:3],yy[:,:,:3]),attitude=score(pp[:,:,6:9],yy[:,:,6:9]))
        gates.append(metrics[name]['position']['delta_R2']>=.9 and metrics[name]['position']['MAE']<=.0001)
    per_joint={}
    for joint,name in enumerate(['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_roll']):
        per_joint[name]={path:score(prediction[:,joint,j,:,:3],truth[:,joint,j,:,:3]) for j,path in enumerate(['direct','reference','total'])}
    interaction=truth[:,:,2]-truth[:,:,0]-truth[:,:,1]
    decomposition={}
    for j,name in enumerate(['direct','reference','total']):
        a=truth[:,:,j];decomposition[name]=dict(position_rms_mm=float(np.sqrt(np.mean(a[...,:3]**2))*1000),attitude_rms_deg=float(np.sqrt(np.mean(a[...,6:9]**2))*180/np.pi))
    decomposition['interaction']=dict(position_rms_mm=float(np.sqrt(np.mean(interaction[...,:3]**2))*1000),attitude_rms_deg=float(np.sqrt(np.mean(interaction[...,6:9]**2))*180/np.pi))
    # Energy terms need not sum to one: direct/reference responses can cancel.
    checks=dict(null_max=float(abs(z['null']).max()),path_isolation_max=float(abs(z['checks']).max()),
        initial_state_max=float(abs(x[:,:,:,0]).max()),clock_max=float(abs(z['pre'][:,:,:,1:]-z['post'][:,:,:,:-1]).max()),
        independent_input_rank=int(np.linalg.matrix_rank(tu.reshape(-1,11)/su)))
    applied=z['applied'];checks.update(scale_min=float(applied[...,5].min()),motor_min=float(applied[...,6:10].min()),motor_max=float(applied[...,6:10].max()))
    native=verify_native_operator(W,sx,su,u[24,0,2],z['pre'][24,0,0,0],z['input'][24,0,0],z['post'][24,0,0],prediction[0,0,2])
    assert native['max_error']<1e-7
    r=dict(seed=seed,ridge=ridge,metrics=metrics,per_joint=per_joint,decomposition=decomposition,checks=checks,native_operator=native,
        gate_pass=bool(all(gates) and checks['null_max']<1e-7 and checks['path_isolation_max']<1e-7 and checks['initial_state_max']<1e-7),
        meaning='controlled target-policy path effects; direct includes physical arm reaction plus existing CoM compensation and closed-loop feedback. Not raw force or unique internal graph edges.')
    np.savez(p/'identified_model.npz',W=W,sx=sx,su=su,prediction=prediction,truth=truth,interaction=interaction)
    (p/'identification.json').write_text(json.dumps(r,indent=2));print(json.dumps(r),flush=True)
    return r

if __name__=='__main__':
    reports=[evaluate(seed) for seed in SEEDS]
    (ROOT/'identification.json').write_text(json.dumps(dict(all_gates_pass=all(r['gate_pass'] for r in reports),seeds=reports),indent=2))
