"""Train/validation/test config-separated controlled state transition model.
Scores residual response, not known reference displacement or absolute hover.
"""
from pathlib import Path
import json,numpy as np
ROOT=Path(__file__).resolve().parent/'results/matched_causal_v4'
def score(p,t):
    den=np.sum((t-t.mean((0,1),keepdims=True))**2)
    return dict(delta_R2=float(1-((p-t)**2).sum()/den) if den>1e-20 else None,MAE=float(abs(p-t).mean()),max_error=float(abs(p-t).max()),signal_rms=float(np.sqrt(np.mean(t*t))))
def evaluate(seed):
    folder=ROOT/f'seed_{seed}';z=np.load(folder/'pairs.npz');config=z['metadata'][:,0]
    xp=z['cf_pre']-z['factual_pre'];yp=z['cf_post']-z['factual_post'];u=z['cf_input']-z['factual_input']
    train=config<32;valid=(config>=32)&(config<40);test=config>=40
    sx=xp[train].std((0,1)).clip(1e-8);su=u[train].std((0,1)).clip(1e-8)
    X=np.concatenate([xp/sx,u/su],axis=-1);Y=yp/sx
    def rollout(W,sel):
        current=xp[sel,0]/sx;rows=[]
        for t in range(60):
            current=np.c_[current,u[sel,t]/su]@W;rows.append(current*sx)
        return np.stack(rows,axis=1)
    def residual_position(pred,sel):return pred[:,:,:3]-u[sel,:,5:8]
    target=yp[:,:,:3]-u[:,:,5:8]
    fitx=X[train].reshape(-1,44);fity=Y[train].reshape(-1,33);candidates=[]
    for ridge in [1e-6,1e-4,.01,.1,1.]:
        W=np.linalg.solve(fitx.T@fitx+ridge*len(fitx)*np.eye(44),fitx.T@fity)
        prediction=rollout(W,valid)
        # Select with validation only; physically scale position/attitude errors.
        loss=np.mean(((residual_position(prediction,valid)-target[valid])/.001)**2)+np.mean(((prediction[:,:,6:9]-yp[valid,:,6:9])/.01)**2)
        candidates.append((float(loss),ridge,W))
    _,ridge,W=min(candidates,key=lambda x:x[0]);prediction=rollout(W,test)
    # Verify structured time repropagation against the unmodified CausalPhi
    # node_clamp on one 8-step example. Full 60-step propagation uses the same
    # triangular recurrence to avoid dense multi-thousand-node inversions.
    import torch,importlib.util
    from analyze_causal_yaw90_e2 import Identity
    torch.set_num_threads(2)
    path=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\module5_manipulation.py')
    spec=importlib.util.spec_from_file_location('matched_phi',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    episode=np.flatnonzero(test)[0];T=8;D=1+33+T*11+T*33;states_start=1+33+T*11
    G=torch.zeros(D,D,dtype=torch.float64)
    for t in range(T):
        ui=34+t*11;si=states_start+t*33;prev=1 if t==0 else si-33
        G[0,ui:ui+11]=torch.from_numpy(u[episode,t]/su)
        G[ui:ui+11,si:si+33]=torch.from_numpy(W[33:])
        G[prev:prev+33,si:si+33]=torch.from_numpy(W[:33])
    factual=np.r_[0.,z['factual_pre'][episode,0]/sx,(z['factual_input'][episode,:T]/su).reshape(-1),(z['factual_post'][episode,:T]/sx).reshape(-1)]
    cf,_,_,_=module.unified_pulse_space_manipulation(torch.from_numpy(factual).reshape(1,1,D,1),Identity(),G,
       mode='node_clamp',clamp_node=0,clamp_val=torch.tensor([1.],dtype=torch.float64),lock_non_descendants=False)
    phi_delta=cf.numpy().reshape(-1)[states_start:].reshape(T,33)*sx-z['factual_post'][episode,:T]
    recurrence=prediction[0,:T];operator_error=float(abs(phi_delta-recurrence).max());assert operator_error<1e-7
    metrics=dict(residual_position=score(residual_position(prediction,test),target[test]),
                 attitude=score(prediction[:,:,6:9],yp[test,:,6:9]),absolute_position_delta=score(prediction[:,:,:3],yp[test,:,:3]),
                 zero_residual_baseline=score(np.zeros_like(target[test]),target[test]))
    passed=metrics['residual_position']['delta_R2']>=.9 and metrics['residual_position']['MAE']<=.0001 and metrics['attitude']['delta_R2']>=.9
    r=dict(seed=seed,train_configs=32,validation_configs=8,test_configs=10,pairs_test=int(test.sum()),
      ridge=ridge,metrics=metrics,gate_pass=bool(passed),null_max=float(abs(z['null_repeat']).max()),
      upstream_short_operator_error=operator_error,
      clock_error=float(abs(z['cf_pre'][:,1:]-z['cf_post'][:,:-1]).max()),
      initial_state_error=float(abs(xp[:,0]).max()),model='normalized controlled linear transition, 33 states + 11 logged inputs',
      caveat='input coefficients not uniquely causal: references are regenerated from arm targets; only this joint do-policy is tested')
    np.savez(folder/'model_and_predictions.npz',W=W,state_scale=sx,input_scale=su,prediction_delta=prediction,truth_delta=yp[test],input_delta=u[test],metadata=z['metadata'][test])
    (folder/'validation.json').write_text(json.dumps(r,indent=2),encoding='utf-8');print(json.dumps(r),flush=True)
    return r
if __name__=='__main__':
    reports=[evaluate(s) for s in [1806,1807,1808]]
    (ROOT/'validation.json').write_text(json.dumps(dict(all_gates_pass=all(r['gate_pass'] for r in reports),seeds=reports),indent=2),encoding='utf-8')
