"""Old-mount short-window model evaluated on new 90-degree PhysX responses.

Three seen joint/height contexts, changed mounting: a transfer diagnostic,
not a new held-out-context evaluation or full mechanism-graph score.
"""
from pathlib import Path
import json
import numpy as np
import torch

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/causal_yaw90_transition'

def main():
    schema=json.loads((OUT/'schema.json').read_text())
    load=lambda name:torch.load(OUT/name,weights_only=True).numpy()[...,0]
    y,f,pre=load('q_corpus.pt'),load('q_factual.pt'),load('q_pre.pt')
    metadata=np.load(OUT/'episode_metadata.npy')
    models=np.load(ROOT/'results/causal_e2_pilot/predictions.npz')['models']
    selected=np.flatnonzero(metadata[:,1]<6);pred=[]
    for i in selected:
        condition=schema['conditions'][int(metadata[i,0])]
        context=np.r_[1.,condition['target'][:5],condition['height']]
        pred.append((context@models[int(metadata[i,1])]).reshape(8,28)*.05*metadata[i,2])
    pred=np.array(pred);truth=(y-f)[selected]
    def score(channels):
        t=truth[:,:,channels];p=pred[:,:,channels]
        denominator=np.sum((t-t.mean((0,1),keepdims=True))**2)
        return dict(delta_R2=float(1-((p-t)**2).sum()/denominator),
                    MAE=float(abs(p-t).mean()),max_error=float(abs(p-t).max()))
    result=dict(scope='old-mount reduced model on 90-degree mounting; 3 seen contexts, 36 command windows; transfer diagnostic only',
        shape=list(y.shape)+[1],
        null_repeat_max=float(torch.load(OUT/'null_repeat.pt',weights_only=True).abs().max()),
        state_continuity_max=float(abs(pre[:,1:,:21]-y[:,:-1,:21]).max()),finite=bool(np.isfinite(y).all()),
        old_model_transfer_position_m=score(slice(6,9)),old_model_transfer_attitude_rad=score(slice(12,15)),
        old_model_transfer_com_m=score(slice(18,21)),asset=schema['follower_asset'],
        asset_sha256=schema['follower_asset_sha256'])
    (OUT/'transition_diagnostic.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    np.savez(OUT/'old_model_transfer.npz',prediction_delta=pred,physx_delta=truth,episode_ids=selected)
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
