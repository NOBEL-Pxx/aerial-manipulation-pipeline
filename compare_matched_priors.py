"""Exploratory response-prior comparison after all held-out gates pass.
This is NOT action-policy training or closed-loop controller deployment.
"""
from pathlib import Path
import json,numpy as np
from analyze_matched_tracking import score
ROOT=Path(__file__).resolve().parent/'results/matched_causal_v4'
def main():
    gate=json.loads((ROOT/'validation.json').read_text());assert gate['all_gates_pass']
    reports=[]
    for seed in [1806,1807,1808]:
        folder=ROOT/f'seed_{seed}';z=np.load(folder/'pairs.npz');model=np.load(folder/'model_and_predictions.npz')
        config=z['metadata'][:,0];train=config<32;val=(config>=32)&(config<40);test=config>=40
        u=z['cf_input']-z['factual_input'];dy=z['cf_post']-z['factual_post']
        truth=np.concatenate([dy[:,:,:3]-u[:,:,5:8],dy[:,:,6:9]],-1)
        # Ordinary response prior: non-temporal flattened ridge mapping of known
        # plans and factual initial context. Train/val/test are whole configs.
        X=np.c_[u.reshape(len(u),-1),z['factual_pre'][:,0,[12,13,14,15,16,2]]]
        xm=X[train].mean(0);xs=X[train].std(0).clip(1e-8);X=(X-xm)/xs
        Y=truth.reshape(len(u),-1);ym=Y[train].mean(0);ys=Y[train].std(0).clip(1e-8);Y=(Y-ym)/ys
        candidates=[]
        for ridge in [1e-4,.01,.1,1.]:
            alpha=np.linalg.solve(X[train]@X[train].T+ridge*train.sum()*np.eye(train.sum()),Y[train])
            pred=X[val]@X[train].T@alpha
            candidates.append((float(np.mean((pred-Y[val])**2)),ridge,alpha))
        _,ridge,alpha=min(candidates,key=lambda x:x[0])
        flat=((X[test]@X[train].T@alpha)*ys+ym).reshape(-1,60,6)
        W=model['W'];sx=model['state_scale'];su=model['input_scale'];initial=(z['cf_pre']-z['factual_pre'])[test,0]/sx
        current=initial.copy();wrong=[];wrong_u=u[test].copy();wrong_u[:,:,:5]=wrong_u[:,:,:5][:,:,[4,3,2,1,0]]
        for t in range(60):
            current=np.c_[current,wrong_u[:,t]/su]@W;wrong.append(current*sx)
        wrong=np.stack(wrong,1)
        wrong=np.concatenate([wrong[:,:,:3]-u[test,:,5:8],wrong[:,:,6:9]],-1)
        causal=model['prediction_delta'];causal=np.concatenate([causal[:,:,:3]-u[test,:,5:8],causal[:,:,6:9]],-1)
        variants={'ordinary_flat_ridge':flat,'causal_time_operator':causal,'wrong_joint_pairing':wrong,
                  'ordinary_ARX_same_operator':causal.copy()}
        report=dict(seed=seed,flat_prior_ridge=ridge,scope='remaining-response priors given two known command plans, not robot actions',metrics={})
        for name,pred in variants.items():report['metrics'][name]=dict(position=score(pred[:,:,:3],truth[test,:,:3]),attitude=score(pred[:,:,3:],truth[test,:,3:]))
        report['ordinary_ARX_causal_equivalence']='same learned transition; upstream node_clamp versus structured recurrence verified in validation.json'
        reports.append(report);print(json.dumps(report),flush=True)
    (ROOT/'prior_comparison.json').write_text(json.dumps(dict(seeds=reports,
       caveats=['prior architectures/capacity differ; no causal-theory superiority claim',
                'ordinary ARX is algebraically identical to this time-operator implementation',
                'not a new action generator or closed-loop policy success test']),indent=2),encoding='utf-8')
if __name__=='__main__':main()
