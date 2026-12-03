"""Native signed-scalar adapter with explicit command/state clock.

Allocator identification uses randomized interventional instruments, NOT
absolute cosine similarity or a degree cap. This is a seven-node submodel,
not a claimed complete 28-channel physical DAG.
"""
from pathlib import Path
import json,importlib.util
import numpy as np
import torch
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).parent
DATA=ROOT/'results'/'causal_e1_aligned_signed'
OUT=ROOT/'results'/'causal_native_adapter';OUT.mkdir(exist_ok=True)
load=lambda name:torch.load(DATA/name,weights_only=True).numpy()[...,0].astype('float64')
post,baseline,pre,prebaseline=[load(f) for f in ('q_corpus.pt','q_factual.pt','q_pre.pt','q_pre_factual.pt')]
meta=np.load(DATA/'episode_metadata.npy')
delta=post-baseline
train=meta[:,0]<40;test=~train
allocator=(meta[:,1]>=21)&(meta[:,1]<24)
X=delta[:,0,21:24];Y=delta[:,0,24:28]
B=np.linalg.lstsq(X[train&allocator],Y[train&allocator],rcond=None)[0]
A=np.array([[1,1,1,1],[.1,-.1,.1,-.1],[.1,.1,-.1,-.1],[.07,-.07,-.07,.07]])
truth=np.linalg.pinv(A[1:]).T
predicted=X[test&allocator]@B
res=Y[test&allocator]-predicted
G=np.zeros((7,7));G[:3,3:]=B
mask=np.zeros_like(G,dtype=bool);mask[:3,:]=True;np.fill_diagonal(mask,False)
true_edges=np.zeros_like(mask);true_edges[:3,3:]=abs(truth)>1e-6
pred_edges=abs(G)>1e-3
tp=int((pred_edges&true_edges&mask).sum());fp=int((pred_edges&~true_edges&mask).sum());fn=int((~pred_edges&true_edges&mask).sum())
# Call upstream node_clamp on the measured factual seven-node submodel.
# Identity gauge retains physical scalar semantics. Non-descendant locking OFF.
module=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\module5_manipulation.py')
spec=importlib.util.spec_from_file_location('causalphi_manipulation',module)
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class IdentityGauge:
    def forward_rotate(self,x):return x
    def inverse_rotate(self,x):return x
cf_errors=[];unchanged=[]
for i in np.flatnonzero(test&allocator):
    j=int(meta[i,1])-21
    factual=torch.from_numpy(baseline[i,0,21:28]).reshape(1,1,7,1)
    result,_,_,_=m.unified_pulse_space_manipulation(factual,IdentityGauge(),torch.tensor(G),
        mode='node_clamp',clamp_node=j,clamp_val=torch.tensor([post[i,0,21+j]]),
        lock_non_descendants=False)
    cf=result.numpy().reshape(7)
    cf_errors.append(cf[3:]-post[i,0,24:28])
    unchanged.append(np.max(abs(cf[:3][np.arange(3)!=j]-baseline[i,0,21:24][np.arange(3)!=j])))
errors=np.stack(cf_errors)
clock_error=float(np.max(np.abs(pre[:,1:,:21]-post[:,:-1,:21])))
# First sample starts after a true state intervention; subsequent continuity
# must hold. Commands excluded from equality because each tick recomputes them.
response_r2=1-float(np.sum(res**2))/float(np.sum((Y[test&allocator]-Y[test&allocator].mean(0))**2))
report=dict(scope='allocator only: 3 requested torques -> 4 virtual rotor forces',
    shape=list(post.shape),train_scenarios=list(range(40)),test_scenarios=list(range(40,50)),
    signed_scalar_embedding='identity; signed amplitudes; no cosine/common-mode projection',
    clock='pre state s_t; requested torque/motor u_t; post state s_(t+1)',
    state_continuity_max=clock_error,identified_B=B.tolist(),analytic_B_for_validation_only=truth.tolist(),
    coefficient_max_error=float(abs(B-truth).max()),local_F1=2*tp/max(1,2*tp+fp+fn),
    tp=tp,fp=fp,fn=fn,directed_hamming=fp+fn,held_out_delta_force_R2=response_r2,
    held_out_counterfactual_motor_max_error_N=float(abs(errors).max()),
    non_descendant_error_without_lock=float(max(unchanged)),
    full_arm_body_E2_status='not inferred from this allocator validation')
np.savez(OUT/'allocator_model.npz',B=B,G=G)
(OUT/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
fig,axes=plt.subplots(1,2,figsize=(10,4))
for ax,a,title in zip(axes,(B,truth),('Learned: signed interventions','Analytic allocation (validation only)')):
    im=ax.imshow(a,cmap='coolwarm',vmin=-4,vmax=4);ax.set(title=title,xlabel='Rotor',ylabel='Requested torque');fig.colorbar(im,ax=ax)
fig.tight_layout();fig.savefig(OUT/'allocator_validation.png',dpi=160)
print(json.dumps(report,indent=2))
