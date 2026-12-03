"""Held-out PhysX joint-command counterfactual pilot, 133ms horizon.

Reduced response DAG: command -> time-indexed output. These are total-effect
edges, not a recovered full direct-mechanism graph. Actual joint hard clamps
and long teleoperation trajectories are deliberately NOT claimed here.
"""
from pathlib import Path
import json,importlib.util
import numpy as np
import torch
ROOT=Path(__file__).parent;DATA=ROOT/'results/causal_e1_aligned_signed'
OUT=ROOT/'results/causal_e2_pilot';OUT.mkdir(exist_ok=True)
load=lambda n:torch.load(DATA/n,weights_only=True).numpy()[...,0].astype('float64')
y=load('q_corpus.pt');f=load('q_factual.pt');pre=load('q_pre.pt');pf=load('q_pre_factual.pt')
meta=np.load(DATA/'episode_metadata.npy');schema=json.loads((DATA/'schema.json').read_text())
contexts=np.array([[1.,*c['target'][:5],c['height']] for c in schema['conditions']])
spec=importlib.util.spec_from_file_location('phi_manip',r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\module5_manipulation.py')
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
torch.set_num_threads(1)
class Identity:
    def forward_rotate(self,x):return x
    def inverse_rotate(self,x):return x
pred=[];truth=[];ids=[];ancestor_errors=[];models=[]
for joint in range(6):
    derivative=[]
    for scenario in range(40):
        ip=np.flatnonzero((meta[:,0]==scenario)&(meta[:,1]==joint)&(meta[:,2]==1))[0]
        im=np.flatnonzero((meta[:,0]==scenario)&(meta[:,1]==joint)&(meta[:,2]==-1))[0]
        derivative.append((y[ip]-y[im]).reshape(-1)/.1)
    B=np.linalg.lstsq(contexts[:40],np.array(derivative),rcond=None)[0];models.append(B)
    for i in np.flatnonzero((meta[:,0]>=40)&(meta[:,1]==joint)):
        J=contexts[int(meta[i,0])]@B
        # 0 command root; 1:22 actual pre-state ancestors; 22:246 outputs.
        G=torch.zeros((246,246),dtype=torch.float64);G[0,22:]=torch.from_numpy(J)
        factual=torch.from_numpy(np.r_[0.,pf[i,0,:21],f[i].reshape(-1)]).reshape(1,1,246,1)
        cf,_,_,_=mod.unified_pulse_space_manipulation(factual,Identity(),G,mode='node_clamp',
            clamp_node=0,clamp_val=torch.tensor([.05*meta[i,2]],dtype=torch.float64),lock_non_descendants=False)
        cf=cf.numpy().reshape(-1)
        pred.append(cf[22:].reshape(8,28)-f[i]);truth.append(y[i]-f[i]);ids.append(i)
        ancestor_errors.append(float(abs(cf[1:22]-pre[i,0,:21]).max()))
pred=np.array(pred);truth=np.array(truth);ids=np.array(ids)
def score(p,t):
    denominator=np.sum((t-t.mean(axis=(0,1),keepdims=True))**2)
    return dict(delta_R2=float(1-np.sum((t-p)**2)/denominator) if denominator>1e-20 else None,
                MAE=float(abs(t-p).mean()),max_error=float(abs(t-p).max()))
report=dict(horizon_s=8/60,train_configs=list(range(40)),test_configs=list(range(40,50)),
    intervention='joint target-command +/-0.05rad, NOT actual-angle hard clamp',
    model='7-context linear signed response Jacobian, reduced input-output DAG',
    engine='unmodified module5 node_clamp; identity gauge; lock_non_descendants=False',
    per_joint={},ancestor_invariance_max=max(ancestor_errors),
    limitations=['not long-trajectory E2 acceptance','not full physical direct-graph recovery',
                 'non-descendant test covers pre-state ancestors only'])
for joint in range(6):
    sel=meta[ids,1]==joint
    report['per_joint'][str(joint)]={
        'position_m':score(pred[sel,:,6:9],truth[sel,:,6:9]),
        'attitude_rad':score(pred[sel,:,12:15],truth[sel,:,12:15]),
        'body_rate_rad_s':score(pred[sel,:,15:18],truth[sel,:,15:18])}
report['pooled_position_m']=score(pred[:,:,6:9],truth[:,:,6:9])
report['pooled_attitude_rad']=score(pred[:,:,12:15],truth[:,:,12:15])
np.savez(OUT/'predictions.npz',prediction_delta=pred,physx_delta=truth,episode_ids=ids,models=np.array(models))
(OUT/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))
