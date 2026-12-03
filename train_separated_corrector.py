"""Train a bounded, one-pass reference-action corrector after identification.

This is a small supervised MLP, not a diffusion/flow model or a contact policy.
The causal prior is a path-separated controlled transition, algebraically ARX.
Reference probe outcomes supply training labels, never inference observations.
"""
from pathlib import Path
import json,numpy as np,torch
from scipy.optimize import lsq_linear
from separated_tracking_collect import plans,basis,context
ROOT=Path(__file__).resolve().parent/'results/separated_causal_v5'
VARIANTS=['ordinary','causal','shuffled','reference_only']
BOUND=.003

def raw_roll(W,u):
    state=np.zeros(33);result=[]
    for v in u:
        state=np.r_[state,v]@W;result.append(state.copy())
    return np.array(result)

def coefficient(error,sensitivity):
    # Fixed mild Tikhonov penalty, in metres. Identical inverse for all labels.
    S=sensitivity.reshape(-1,3);e=error.reshape(-1)
    return lsq_linear(np.r_[S,.1*np.eye(3)],np.r_[-e,np.zeros(3)],bounds=(-BOUND,BOUND),tol=1e-10).x

def prior(condition,initial,W,wrong=False,reference_only=False):
    u=plans(condition);base=np.r_[np.asarray(condition['home'])[:5],np.asarray(condition['tool_target'])-__import__('tool_kinematics').evaluate(np.asarray(condition['home'])[:5],FK['center'],FK['weights'])[0],np.zeros(3)]
    delta=u-base
    if wrong:delta[:,:5]=delta[:,:5][:,::-1]
    if reference_only:delta[:,:5]=0.
    pred=raw_roll(W,delta)
    error=initial[:3]-base[5:8]+pred[:,:3]-delta[:,5:8]
    b,bd=basis();sens=[]
    for j in range(3):
        probe=np.zeros((60,11));probe[:,5+j]=b;probe[:,8+j]=bd
        sens.append(raw_roll(W,probe)[:,:3])
    return coefficient(error,np.stack(sens,-1))

FK=np.load(Path(__file__).resolve().parent/'results/yaw90_kinematic_v3/fk_model.npz')

def features(condition,initial):
    u=plans(condition)
    return np.r_[context(condition),initial[:3]-u[0,5:8],initial[3:12]]

def network(n):return torch.nn.Sequential(torch.nn.Linear(n,32),torch.nn.Tanh(),torch.nn.Linear(32,32),torch.nn.Tanh(),torch.nn.Linear(32,3))

class FrozenCorrector:
    def __init__(self,folder):
        self.folder=folder;z=np.load(folder/'normalization.npz');self.mu=z['mu'];self.sd=z['sd'];self.W=z['W']
        self.models={}
        for v in VARIANTS:
            self.models[v]=[]
            for seed in range(3):
                model=network(len(self.mu));model.load_state_dict(torch.load(folder/f'{v}_{seed}.pt',map_location='cpu',weights_only=True));model.eval();self.models[v].append(model)
    def predict(self,condition,initial,variant):
        x=torch.from_numpy(((features(condition,initial)-self.mu)/self.sd).astype(np.float32))
        with torch.no_grad():residual=np.mean([m(x).numpy() for m in self.models[variant]],axis=0)*BOUND
        p=np.zeros(3) if variant=='ordinary' else prior(condition,initial,self.W,variant=='shuffled',variant=='reference_only')
        return np.clip(p+residual,-BOUND,BOUND)

def main():
    assert json.loads((ROOT/'identification.json').read_text())['all_gates_pass'],'Identification gate failed; no training'
    out=ROOT/'corrector';out.mkdir(exist_ok=True)
    if (out/'training.json').exists():raise RuntimeError('Refusing overwrite trained experiment')
    weights=[]
    for seed in [1906,1907,1908]:
        z=np.load(ROOT/f'seed_{seed}/identified_model.npz')
        weights.append(z['W']/np.r_[z['sx'],z['su']][:,None]*z['sx'][None,:])
    # Only train-split transitions fitted above; aggregation uses no test outcomes.
    W=np.mean(weights,axis=0);X=[];Y=[];P=[];splits=[];metadata=[];oracle_losses=[]
    for seed in [1906,1907,1908]:
        p=ROOT/f'seed_{seed}';z=np.load(p/'factorial.npz');schema=json.loads((p/'schema.json').read_text())
        for i,condition in enumerate(schema['conditions']):
            initial=z['pre'][i,0,0,0];a=z['input'][i,0,0];truth=z['post'][i,0,0]
            error=truth[:,:3]-a[:,5:8]
            sensitivity=np.moveaxis((z['probe_post'][i,:,:,:3]-truth[None,:,:3])/.001,0,-1)
            label=coefficient(error,sensitivity)
            X.append(features(condition,initial));Y.append(label/BOUND)
            P.append([np.zeros(3),prior(condition,initial,W),prior(condition,initial,W,True),prior(condition,initial,W,reference_only=True)])
            splits.append(0 if i<18 else 1 if i<24 else 2);metadata.append([seed,i])
            oracle_losses.append([float(np.sqrt(np.mean(error**2))),float(np.sqrt(np.mean((error+np.einsum('tij,j->ti',sensitivity,label))**2)))])
    X=np.array(X);Y=np.array(Y);P=np.array(P)/BOUND;splits=np.array(splits);train=splits==0;val=splits==1;test=splits==2
    mu=X[train].mean(0);sd=X[train].std(0).clip(1e-6);xt=torch.from_numpy(((X-mu)/sd).astype(np.float32));yt=torch.from_numpy(Y.astype(np.float32))
    torch.set_num_threads(2);results={};predictions={}
    for j,v in enumerate(VARIANTS):
        results[v]=[];prediction=[]
        pt=torch.from_numpy(P[:,j].astype(np.float32))
        for seed in range(3):
            torch.manual_seed(seed);model=network(X.shape[1]);opt=torch.optim.AdamW(model.parameters(),lr=.002,weight_decay=.001)
            best=float('inf');beststate=None;bestepoch=0
            for epoch in range(800):
                opt.zero_grad();loss=((model(xt[train])-(yt-pt)[train])**2).mean();loss.backward();opt.step()
                with torch.no_grad():vl=float(((torch.clamp(model(xt[val])+pt[val],-1,1)-yt[val])**2).mean())
                if vl<best:best=vl;beststate={k:t.detach().clone() for k,t in model.state_dict().items()};bestepoch=epoch
            model.load_state_dict(beststate);torch.save(beststate,out/f'{v}_{seed}.pt')
            with torch.no_grad():pred=torch.clamp(model(xt)+pt,-1,1).numpy()*BOUND
            prediction.append(pred);mae=float(abs(pred[test]-Y[test]*BOUND).mean()*1000)
            results[v].append(dict(training_seed=seed,selected_epoch=bestepoch,validation_loss=best,test_coefficient_MAE_mm=mae))
        predictions[v]=np.mean(prediction,axis=0)
    np.savez(out/'normalization.npz',mu=mu,sd=sd,W=W)
    np.savez(out/'offline_predictions.npz',labels=Y*BOUND,priors=P*BOUND,split=splits,metadata=metadata,oracle_losses=oracle_losses,**predictions)
    report=dict(variants=results,architecture=f'{X.shape[1]}-32-32-3 tanh',parameters=sum(p.numel() for p in network(X.shape[1]).parameters()),
        budget='800 epochs each, same AdamW and initialization seeds; validation selects checkpoint; three-checkpoint ensemble for PhysX',
        train_configs=int(train.sum()),validation_configs=int(val.sum()),test_configs=int(test.sum()),bound_m=BOUND,
        prediction_scope='one pass outputs 3 reference-offset coefficients; velocity is analytical derivative; no actuator override or contact controller',
        caveat='Causal prior is identified path-separated ARX; gains cannot be assigned to CausalPhi algebra alone. Coefficient-label accuracy is not a physical control score.')
    (out/'training.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
if __name__=='__main__':main()
