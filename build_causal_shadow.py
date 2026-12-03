"""Integrate graph reachability and calibrated FIR in a read-only E2 shadow.
Health remains UNVALIDATED; no actuator or controller calls are exposed.
"""
from pathlib import Path
import sys,json,shutil
import numpy as np
import torch
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core')
from module2_control import estimate_corpus_base_matrices_control
from head_to_head4 import CH,reachability_mask
from analyze_causal_yaw90_e2 import CHANNELS,phi_counterfactual,core_module,score

def main():
    torch.set_num_threads(2)
    base=ROOT/'results/causal_yaw90_e2';out=ROOT/'results/harness_integration_audit';folder=out/'shadow_seed_1106'
    folder.mkdir(parents=True,exist_ok=True)
    z=np.load(base/'seed_1106/long_steps.npz');delta=z['post'].astype('float64')-z['factual'];train=z['metadata'][:,0]<40
    sd=delta[train].std((0,1)).clip(1e-9);mu=delta[train].mean((0,1))
    _,_,g0,g1=estimate_corpus_base_matrices_control(torch.from_numpy(((delta[train]-mu)/sd)[...,None]),CH,
        lmbda_law=.05,integrator_prior=True)
    # The injected integrator edges are used for connectivity only. Their legacy
    # dt weights are NOT used as quantitative dynamics or health parameters.
    masks=np.stack(reachability_mask(g0,g1))
    models=np.load(base/'analysis_1106/calibrated_model.npz')['models'].copy()
    for j in range(6):models[j].reshape(7,60,28)[:,:,~masks[j]]=0.
    np.savez(folder/'predictions.npz',models=models,masks=masks,G0=g0.numpy(),G1=g1.numpy())
    schema=json.loads((base/'seed_1106/schema.json').read_text());w=np.load(base/'seed_1106/trajectory_clamps.npz')
    module=core_module();pred=[];truth=[]
    for i,(config,joint) in enumerate(w['metadata'].astype(int)):
        assert config>=40
        c=schema['conditions'][config];context=np.r_[1.,c['target'][:5],c['height']]
        kernel=(context@models[joint]).reshape(60,28)
        factual=w['factual'][i][:,CHANNELS]
        d,_=phi_counterfactual(module,factual,w['factual_pre'][i,0,:21].astype('float64'),
            kernel[:,CHANNELS],-w['command_delta'][i,:,joint])
        pred.append(d);truth.append((w['post'][i]-w['factual'][i])[:,CHANNELS])
    pred=np.stack(pred);truth=np.stack(truth)
    report=json.loads((base/'analysis_1106/report.json').read_text())
    report.update(engineering_gate_pass=None,shadow_pipeline=True,health_status='UNVALIDATED - OFFLINE DIAGNOSTIC ONLY',
        mask_channels_per_joint=masks.sum(1).tolist(),injected_prior_blocks=2,discovered_block_claim='6/8 plus 2 prior blocks',
        metrics={k:score(pred[:,:,idx],truth[:,:,idx]) for k,idx in [('trajectory_position_m',slice(0,3)),('trajectory_attitude_rad',slice(3,6))]})
    report['per_joint']={str(j):{'position_m':score(pred[w['metadata'][:,1]==j,:,:3],truth[w['metadata'][:,1]==j,:,:3])} for j in range(6)}
    (folder/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    shutil.copy2(base/'model_contract.json',out/'model_contract.json')
    np.savez(folder/'shadow_predictions.npz',prediction_delta=pred,physx_delta=truth)
    print(json.dumps(dict(mask_channels=report['mask_channels_per_joint'],metrics=report['metrics'],health=report['health_status'])))

if __name__=='__main__':main()
