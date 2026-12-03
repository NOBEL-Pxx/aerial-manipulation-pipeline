"""Read-only CausalPhi diagnostic; partial allocator score is NOT full graph F1."""
import importlib.util
import types
import json
import hashlib
from pathlib import Path
import numpy as np
import torch
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).parent
OUT=ROOT/'results'/'causal_e1'
ENGINE=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\module2_chrono_inspre.py')
torch.set_num_threads(1)
spec=importlib.util.spec_from_file_location('causalphi_engine',ENGINE)
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
response=torch.load(OUT/'q_response.pt',weights_only=True)
raw=torch.load(OUT/'q_corpus.pt',weights_only=True)
meta=np.load(OUT/'episode_metadata.npy')
cut=max(1,int((meta[:,0].max()+1)*.8))
train=meta[:,0]<cut;test=~train
if not test.any():test=~train
scale=response[train].flatten(0,1).std(0).clamp_min(1e-5)
q=response/scale
projected=m.extract_clean_innovations(q)
unprojected=m.extract_clean_innovations(q,use_common_mode_proj=False)
ratio=float(projected.square().sum()/unprojected.square().sum().clamp_min(1e-12))
report=dict(shape=list(raw.shape),dtype=str(raw.dtype),train_scenarios=list(range(cut)),
            test_scenarios=sorted(set(meta[test,0].tolist())),common_projection_energy_ratio=ratio,
            engine_sha256=hashlib.sha256(ENGINE.read_bytes()).hexdigest(),variants={})
truth=np.zeros((28,28),dtype=bool);mask=np.zeros_like(truth)
for i in range(21,24):
    for j in range(21,28):
        if i!=j:mask[i,j]=True
        if j>=24:truth[i,j]=True
for name in ('stock_d1','native_state_no_visual_projection'):
    if name=='stock_d1':base_fn=m.estimate_corpus_base_matrices;use_proj=True
    else:
        # Same estimator bytecode; only the state adapter disables video-style
        # scalar projection. Upstream source remains unmodified.
        namespace=dict(m.__dict__)
        def native_innovations(x,**kwargs):
            kwargs['use_common_mode_proj']=False
            return m.extract_clean_innovations(x,**kwargs)
        namespace['extract_clean_innovations']=native_innovations
        f=m.estimate_corpus_base_matrices.__wrapped__
        base_fn=types.FunctionType(f.__code__,namespace,f.__name__,f.__defaults__)
        use_proj=False
    rb0,rb1,_,_=base_fn(q[train])
    graphs=[];max_graphs=[];diagonal=[]
    for i in np.flatnonzero(test):
        g,v,u=m.solve_bilevel_chrono_inspre(q[i:i+1],rb0,rb1,use_common_mode_proj=use_proj)
        graphs.append(torch.stack([g[t*28:(t+1)*28,t*28:(t+1)*28].abs() for t in range(8)]).mean(0))
        max_graphs.append(torch.stack([g[t*28:(t+1)*28,t*28:(t+1)*28].abs() for t in range(8)]).amax(0))
        diagonal.append(float((v.diag()-1).abs().max()))
    graph=torch.stack(graphs).mean(0).numpy()
    pred=graph>.09
    tp=int((pred&truth&mask).sum());fp=int((pred&~truth&mask).sum());fn=int((~pred&truth&mask).sum())
    metrics=dict(scope='18 known allocator pairs only; not full physical graph',
                 threshold=.09,tp=tp,fp=fp,fn=fn,F1=2*tp/max(1,2*tp+fp+fn),
                 directed_hamming=int(((pred!=truth)&mask).sum()),
                 forced_V_diagonal_error=max(diagonal))
    report['variants'][name]=metrics
    max_graphs=torch.stack(max_graphs).numpy()
    conditioned=np.zeros((28,28))
    for source in range(21,24):
        selected=meta[test,1]==source
        conditioned[source]=max_graphs[selected,source,:].mean(0)
    prediction=conditioned>.09
    tpc=int((prediction&truth&mask).sum());fpc=int((prediction&~truth&mask).sum());fnc=int((~prediction&truth&mask).sum())
    metrics['source_conditioned_time_max_diagnostic']=dict(tp=tpc,fp=fpc,fn=fnc,
        F1=2*tpc/max(1,2*tpc+fpc+fnc),directed_hamming=fpc+fnc,
        note='secondary aggregation audit: source-intervened windows, time-max then scenario-mean')
    np.save(OUT/(name+'_G_mean.npy'),graph)
    plt.figure(figsize=(8,7));plt.imshow(graph,cmap='magma');plt.colorbar()
    plt.title(name+' | held-out mean same-time |G|');plt.xlabel('Destination channel');plt.ylabel('Source channel')
    plt.tight_layout();plt.savefig(OUT/(name+'_heatmap.png'),dpi=160);plt.close()
# Interventional TOTAL effects, not a ground-truth direct adjacency matrix.
effects=np.full((28,28),np.nan)
for j in range(28):
    subset=response[meta[:,1]==j,...,0]
    if len(subset):effects[j]=subset.abs().amax(1).mean(0).numpy()
np.save(OUT/'total_effects_native_units.npy',effects)
null=torch.load(OUT/'null_repeat.pt',weights_only=True)
report['null_repeat_max']=float(null.abs().max())
report['nonfinite_count']=int((~torch.isfinite(raw)).sum())
(OUT/'engine_diagnostic.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))
