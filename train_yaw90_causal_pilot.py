"""State/oracle-conditioned first training pilot, NOT a deployed flight policy."""
from pathlib import Path
import json,copy
import numpy as np
import torch
from torch import nn
from scipy.linalg import solve_triangular,toeplitz
ROOT=Path(__file__).resolve().parent;BASE=ROOT/'results/yaw90_grasp_v1';OUT=BASE/'training_v1_10hz'
H=8

def calibration():
    p=BASE/'operating_calibration';s=json.loads((p/'schema.json').read_text());z=np.load(p/'long_steps.npz');m=z['metadata']
    contexts=np.array([[1.,*c['target'][:5],c['height']] for c in s['conditions']]);models=[]
    for j in range(6):
        rows=[]
        for c in range(16):
            a=np.flatnonzero((m[:,0]==c)&(m[:,1]==j)&(m[:,2]==1))[0];b=np.flatnonzero((m[:,0]==c)&(m[:,1]==j)&(m[:,2]==-1))[0]
            u=z['applied_target'][a,:,j]-z['applied_target'][b,:,j]
            rows.append(solve_triangular(np.tril(toeplitz(np.diff(np.r_[0.,u]))),z['post'][a]-z['post'][b],lower=True).reshape(-1))
        models.append(np.linalg.lstsq(contexts[:16],np.array(rows),rcond=None)[0])
    models=np.array(models);pred=[];truth=[]
    from analyze_causal_yaw90_e2 import fir_response,score
    for i in np.flatnonzero(m[:,0]>=16):
        c,j,_=m[i].astype(int);kernel=(contexts[c]@models[j]).reshape(60,28)
        pred.append(fir_response(kernel,z['applied_target'][i,:,j]-z['factual_applied_target'][i,:,j]));truth.append(z['post'][i]-z['factual'][i])
    pred=np.array(pred);truth=np.array(truth)
    r={name:score(pred[:,:,idx],truth[:,:,idx]) for name,idx in [('position_m',slice(6,9)),('attitude_rad',slice(12,15))]}
    assert all(v['delta_R2']>.9 for v in r.values()),'Operating-pose calibration failed'
    (OUT/'operating_calibration_validation.json').write_text(json.dumps(r,indent=2),encoding='utf-8')
    return models,contexts[:16,1:].min(0),contexts[:16,1:].max(0)

def dataset(seeds):
    xx=[];yy=[];pp=[]
    for seed in seeds:
        p=BASE/f'demonstrations/seed_{seed}'
        assert json.loads((p/'summary.json').read_text())['combined_pass'],'Failed demonstrations cannot be silently trained as success'
        d=np.load(p/'demonstration.npz');o=d['observation'];a=d['action'];phase=d['phase']
        # Raw observation's final reference is already updated by the expert.
        # Drop it and reconstruct the PREVIOUS reference, avoiding target leakage.
        previous=np.vstack([a[0,:3],a[:-1,:3]])
        x=np.c_[o[:,:41],previous,np.eye(8)[phase]]
        for i in range(0,len(a)-H*6,6):
            actions=[]
            for k in range(H):
                start=i+k*6;end=start+5
                action=a[end].copy();action[:3]-=previous[start]
                actions.append(action)
            xx.append(x[i]);yy.append(np.stack(actions));pp.append(phase[i])
    return np.asarray(xx,dtype='float32'),np.asarray(yy,dtype='float32'),np.asarray(pp)

class Refiner(nn.Module):
    def __init__(self):
        super().__init__();self.x=nn.Linear(10,128);self.c=nn.Linear(53,128);self.pos=nn.Parameter(torch.zeros(1,H+1,128))
        self.layers=nn.TransformerEncoder(nn.TransformerEncoderLayer(128,4,512,dropout=0.,batch_first=True),2,enable_nested_tensor=False)
        self.out=nn.Linear(128,10)
    def forward(self,x,c,t):
        z=torch.cat([self.c(torch.cat([c,t],-1))[:,None],self.x(x)],1)+self.pos
        return self.out(self.layers(z)[:,1:])

def main():
    global BASE,OUT
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('--prepare-only',action='store_true');ap.add_argument('--base',type=Path);ap.add_argument('--seed-start',type=int,default=1500);args=ap.parse_args()
    if args.base:BASE=args.base;OUT=BASE/'training_v1_10hz'
    torch.set_num_threads(2);torch.manual_seed(2026);OUT.mkdir(exist_ok=True)
    models,lo,hi=calibration()
    start=args.seed_start
    data=[dataset(range(start,start+8)),dataset([start+8,start+9]),dataset([start+10,start+11])]
    xm=data[0][0].mean(0);xs=data[0][0].std(0).clip(.001);ym=data[0][1].mean((0,1));ys=data[0][1].std((0,1)).clip(.001)
    if args.prepare_only:
        np.savez(OUT/'prepared_normalization_and_model.npz',xm=xm,xs=xs,ym=ym,ys=ys,models=models,context_min=lo,context_max=hi)
        (OUT/'prepared.json').write_text(json.dumps(dict(train_episodes=8,validation_episodes=2,test_episodes=2,
            samples=[len(d[0]) for d in data],observation_dim=52,action_dim=10,horizon=8,
            previous_reference_reconstructed_without_target_leakage=True,neural_training_started=False),indent=2),encoding='utf-8')
        print('Prepared; no neural training performed',flush=True);return
    dev='cuda' if torch.cuda.is_available() else 'cpu'
    arrays=[(torch.tensor((x-xm)/xs,device=dev),torch.tensor((y-ym)/ys,device=dev),x,p) for x,y,p in data]
    bc=nn.Sequential(nn.Linear(52,128),nn.GELU(),nn.Linear(128,128),nn.GELU(),nn.Linear(128,H*10)).to(dev)
    opt=torch.optim.AdamW(bc.parameters(),lr=3e-4);rng=np.random.default_rng(2026)
    for _ in range(1000):
        ids=rng.integers(len(arrays[0][0]),size=64);x,y,_,_=arrays[0]
        loss=(bc(x[ids]).reshape(-1,H,10)-y[ids]).square().mean();opt.zero_grad();loss.backward();opt.step()
    bc.eval();torch.save(bc.state_dict(),OUT/'learned_prior.pt')
    priors=[];coverage=[]
    with torch.no_grad():
        for x,y,raw,phase in arrays:
            learned=bc(x).reshape(-1,H,10).cpu().numpy();physical=learned*ys+ym
            context=np.c_[np.ones(len(raw)),raw[:,13:18],raw[:,2]]
            valid=(phase==1)&np.all(context[:,1:]>=lo,1)&np.all(context[:,1:]<=hi,1)
            slopes=np.einsum('nc,jck->njk',context,models[:5].reshape(5,7,60,28)[:,:,5,6:9])
            dq=np.clip(physical[:,:,4:9]-raw[:,None,13:18],-.02,.02)
            effect=np.clip(np.einsum('nhj,njk->nhk',dq,slopes),-.001,.001)*valid[:,None,None]
            wrong=np.clip(np.einsum('nhj,njk->nhk',dq,slopes[:,::-1]),-.001,.001)*valid[:,None,None]
            causal=learned.copy();causal[:,:,:3]-=effect/ys[:3]
            shuffled=learned.copy();shuffled[:,:,:3]-=wrong/ys[:3]
            priors.append({k:torch.tensor(v,device=dev) for k,v in [('learned',learned),('causal',causal),('shuffled',shuffled)]})
            moving=(phase==1)&(np.max(abs(raw[:,19:24]),axis=1)>.01)
            coverage.append(dict(valid_fraction=float(valid.mean()),correction_rms_m=float(np.sqrt((effect**2).mean())),
                moving_samples=int(moving.sum()),moving_correction_rms_m=float(np.sqrt((effect[moving]**2).mean())) if moving.any() else None))
    if valid.any():
        from analyze_causal_yaw90_e2 import core_module,Identity
        i=np.flatnonzero(valid)[0];G=torch.zeros(9,9,dtype=torch.float64)
        G[0,1:6]=torch.from_numpy(dq[i,0].astype('float64'))
        G[1:6,6:9]=torch.from_numpy(slopes[i])
        cf,_,_,_=core_module().unified_pulse_space_manipulation(torch.zeros(1,1,9,1,dtype=torch.float64),Identity(),G,
            mode='node_clamp',clamp_node=0,clamp_val=torch.tensor([1.],dtype=torch.float64),lock_non_descendants=False)
        algebra_error=float(abs(cf.numpy().reshape(-1)[6:9]-dq[i,0]@slopes[i]).max())
        assert algebra_error<1e-10
        (OUT/'prior_math_check.json').write_text(json.dumps(dict(upstream_node_clamp_repropagation_error=algebra_error,
             physical_contact_prediction_claim=False),indent=2),encoding='utf-8')
    def evaluate(net,split,variant):
        x,y,_,_=arrays[split];g=torch.Generator(device=dev).manual_seed(991);pred=[]
        with torch.no_grad():
            for i in range(0,len(x),128):
                eps=torch.randn(y[i:i+128].shape,device=dev,generator=g)
                z=eps if variant=='noise' else .75*priors[split][variant][i:i+128]+.25*eps
                pred.append(z+net(z,x[i:i+128],torch.zeros(len(z),1,device=dev)))
        p=torch.cat(pred);error=(p-y);return float(error.square().mean()),p
    results=[]
    for seed in [17,23,41]:
        for variant in ['noise','learned','causal','shuffled']:
            torch.manual_seed(seed);rng=np.random.default_rng(seed);net=Refiner().to(dev);opt=torch.optim.AdamW(net.parameters(),lr=3e-4)
            best=float('inf');weights=None
            for step in range(600):
                ids=rng.integers(len(arrays[0][0]),size=32);x,y,_,_=arrays[0];target=y[ids]
                eps=torch.randn_like(target);z=eps if variant=='noise' else .75*priors[0][variant][ids]+.25*eps
                t=torch.rand(len(ids),1,device=dev);xt=(1-t[:,:,None])*z+t[:,:,None]*target
                loss=(net(xt,x[ids],t)-(target-z)).square().mean();opt.zero_grad();loss.backward();opt.step()
                if (step+1)%100==0:
                    value,_=evaluate(net,1,variant)
                    if value<best:best=value;weights=copy.deepcopy(net.state_dict())
            net.load_state_dict(weights);value,p=evaluate(net,2,variant)
            error=((p-arrays[2][1]).cpu().numpy()*ys)
            r=dict(seed=seed,variant=variant,validation_normalized_mse=best,test_normalized_mse=value,
                   reference_increment_MAE_mm=float(abs(error[:,:,:3]).mean()*1000),arm_target_MAE_rad=float(abs(error[:,:,4:9]).mean()),
                   gripper_g_MAE=float(abs(error[:,:,9]).mean()),closed_loop_validated=False,parameters=sum(p.numel() for p in net.parameters()))
            moving=(arrays[2][3]==1)&(np.max(abs(arrays[2][2][:,19:24]),axis=1)>.01)
            r['moving_samples']=int(moving.sum())
            r['moving_reference_MAE_mm']=float(abs(error[moving,:,:3]).mean()*1000) if moving.any() else None
            r['moving_arm_MAE_rad']=float(abs(error[moving,:,4:9]).mean()) if moving.any() else None
            torch.save(weights,OUT/f'{variant}_{seed}.pt');results.append(r);print(json.dumps(r),flush=True)
    np.savez(OUT/'normalization_and_causal_model.npz',xm=xm,xs=xs,ym=ym,ys=ys,models=models,context_min=lo,context_max=hi)
    report=dict(scope='small state/oracle and phase-conditioned offline training pilot; not a visual VLA or flight success claim',
        train_episodes=8,validation_episodes=2,test_episodes=2,samples=[len(d[0]) for d in data],coverage=coverage,
        causal_prior='operating-pose signed FIR/CausalPhi-equivalent linear repropagation; position correction capped 1mm; phase1 and in-domain only',
        caveats=['small task and start-jitter range','contact-phase causal correction disabled','no claim of causal improvement from this pilot','no closed-loop learned policy validation'],results=results)
    (OUT/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')

if __name__=='__main__':main()
