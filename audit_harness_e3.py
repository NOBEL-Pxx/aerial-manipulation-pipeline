"""Recheck inherited E3 claims. No upstream/core/controller edits."""
from pathlib import Path
import sys,json,hashlib
import numpy as np
import torch
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
sys.path.insert(0,r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core')
from module2_control import estimate_corpus_base_matrices_control
from causal_e1_collect import CHANNELS
CH=[c.replace('body_rate_','rate_').replace('joint_wrist_roll','joint_wrist_roll') for c in CHANNELS]
CH[:6]=['joint_pan','joint_lift','joint_elbow','joint_wrist_flex','joint_wrist_roll','joint_gripper']
OUT=ROOT/'results/harness_integration_audit'

def load(name):
    p=ROOT/'results'/name/'seed_3106';z=np.load(p/'long_steps.npz')
    delta=z['post'].astype('float64')-z['factual'];train=z['metadata'][:,0]<40
    mu=delta[train].mean((0,1));sd=delta[train].std((0,1)).clip(1e-9)
    return z,delta,train,mu,sd

def fit(x,prior):
    _,_,g0,g1=estimate_corpus_base_matrices_control(torch.from_numpy(x[...,None]),CH,lmbda_law=.05,integrator_prior=prior)
    return g0.numpy(),g1.numpy()

def rho(g0,g1):return float(abs(np.linalg.eigvals(g1@np.linalg.inv(np.eye(28)-g0))).max())

def main():
    torch.set_num_threads(2);OUT.mkdir(parents=True,exist_ok=True)
    datasets={n:load(n) for n in ['causal_stress_unsat','causal_stress_sat','causal_stress_satforced']}
    reference=datasets['causal_stress_unsat'];_,d,tr,mu,sd=reference
    rg0,rg1=fit((d[tr]-mu)/sd,True);V=np.eye(28)-rg0
    reference_x=(d-mu)/sd
    residual=reference_x[:,1:]@V-reference_x[:,:-1]@rg1
    values=(residual*residual).sum((1,2))/(reference_x*reference_x).sum((1,2)).clip(1e-12)
    threshold=float(np.percentile(values[tr],95))
    rows=[]
    for name,(z,d,tr,ownmu,ownsd) in datasets.items():
        x=(d-mu)/sd # Same reference scales for cross-condition residuals.
        old=(d-ownmu)/ownsd
        correct=x[:,1:]@V-x[:,:-1]@rg1
        wrong=x[:,1:]@V.T-x[:,:-1]@rg1.T
        norm=(x*x).sum((1,2)).clip(1e-12)
        entry=dict(dataset=name,heldout_residual_row_median=float(np.median((correct*correct).sum((1,2))[~tr]/norm[~tr])),
            reference_train_p95=threshold,
            heldout_above_reference_p95_fraction=float(((correct*correct).sum((1,2))[~tr]/norm[~tr]>threshold).mean()),
            heldout_residual_transposed_median=float(np.median((wrong*wrong).sum((1,2))[~tr]/norm[~tr])),
            min_thrust_N=float(z['post'][:,:,24:28].min()),max_thrust_N=float(z['post'][:,:,24:28].max()),
            motor_bound_frame_fraction=float(np.any((z['post'][:,:,24:28]<=.10001)|(z['post'][:,:,24:28]>=9.99999),axis=2).mean()),
            spectral={})
        for prior in [False,True]:
            g0,g1=fit(old[tr],prior);entry['spectral']['legacy_prior' if prior else 'no_prior']=rho(g0,g1)
            if prior:
                fixed=g1.copy();weights={}
                for src,dst in [(15,12),(16,13),(17,14),(9,6),(10,7),(11,8)]:
                    fixed[src,dst]=(1/60)*ownsd[src]/ownsd[dst]
                    weights[f'{CH[src]}->{CH[dst]}']=float(fixed[src,dst])
                entry['spectral']['scale_corrected_prior_sensitivity_only']=rho(g0,fixed)
                entry['corrected_prior_weights']=weights
        rows.append(entry)
        print(json.dumps(entry),flush=True)
    result=dict(scope='offline audit, no online detector validation; Euler/body-rate approximation remains',conditions=rows,
        inherited_zero_residual_bug='broadcasting [60,28] with [1,1,28] gives [1,60,28]; xx[1:] empty -> fake zero',
        warnings=['rho below one does not prove instability or a limit cycle',
                  'different yaw authority changes the physical model, not only saturation',
                  'paired post-minus-factual trajectories are not an available single live state stream',
                  'motor bounds are not allocator k-scaling; scale telemetry still required',
                  '8/8 includes two injected prior blocks; not eight discovered blocks'])
    (OUT/'e3_recheck.json').write_text(json.dumps(result,indent=2),encoding='utf-8')

if __name__=='__main__':main()
