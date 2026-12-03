"""Held-out 1 s target-command counterfactuals on the 90-degree installation.

Model: conditional signed FIR total responses, fitted only to training configs.
CausalPhi module5 applies a schedule-level do operation. This reduced response
DAG is not a recovered full mechanism graph or a prospective free-running model.
"""
from pathlib import Path
import argparse,importlib.util,json,time
import numpy as np
import torch
from scipy.linalg import toeplitz,solve_triangular
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parent
CHANNELS=np.array([6,7,8,12,13,14,15,16,17])

def score(prediction,truth):
    residual=prediction-truth
    denominator=np.sum((truth-truth.mean(axis=(0,1),keepdims=True))**2)
    return dict(delta_R2=float(1-np.sum(residual**2)/denominator) if denominator>1e-20 else None,
                MAE=float(abs(residual).mean()),max_error=float(abs(residual).max()))

def fir_response(step_kernel,dose):
    increments=np.diff(np.r_[0.,dose])
    return np.stack([np.convolve(increments,step_kernel[:,j])[:len(dose)] for j in range(step_kernel.shape[1])],axis=1)

def core_module():
    path=Path(r'C:\Users\Administrator\Downloads\CausalPhi_CVPR\core\module5_manipulation.py')
    spec=importlib.util.spec_from_file_location('phi_e2',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module

class Identity:
    def forward_rotate(self,x):return x
    def inverse_rotate(self,x):return x

def response_graph(step_kernel,dose):
    H=len(dose);width=step_kernel.shape[1];output_start=22+H
    D=output_start+H*width
    G=torch.zeros((D,D),dtype=torch.float64)
    # Two explicit stages: schedule gate -> applied-target deltas -> body
    # responses. Dynamics edges run only forward in physical time. These are
    # identified total impulse responses, not recovered instantaneous physics.
    G[0,22:output_start]=torch.from_numpy(dose)
    impulse=np.diff(np.vstack([np.zeros((1,width)),step_kernel]),axis=0)
    for k in range(H):
        for t in range(k,H):
            G[22+k,output_start+t*width:output_start+(t+1)*width]=torch.from_numpy(impulse[t-k])
    return G,output_start

def phi_counterfactual(module,factual,initial_state,step_kernel,dose):
    # Root is an exogenous schedule-switch 0->1, not an actual-angle hard clamp.
    G,output_start=response_graph(step_kernel,dose);D=G.shape[0]
    q=torch.from_numpy(np.r_[0.,initial_state,np.zeros(len(dose)),factual.reshape(-1)]).reshape(1,1,D,1)
    cf,_,_,_=module.unified_pulse_space_manipulation(q,Identity(),G,mode='node_clamp',clamp_node=0,
        clamp_val=torch.tensor([1.],dtype=torch.float64),lock_non_descendants=False)
    flat=cf.numpy().reshape(-1)
    assert abs(flat[22:output_start]-dose).max()<1e-10
    return flat[output_start:].reshape(factual.shape)-factual,float(abs(flat[1:22]-initial_state).max())

def evaluate(folder,out,train_count=40):
    schema=json.loads((folder/'schema.json').read_text())
    load=lambda name:torch.load(folder/name,weights_only=True).numpy()
    core=load('q_corpus.pt')[...,0];pre=load('q_pre.pt')[...,0]
    auxpre=load('aux_pre.pt');auxpost=load('aux_post.pt')
    data=np.load(folder/'long_steps.npz');meta=data['metadata'];H=data['post'].shape[1]
    contexts=np.array([[1.,*c['target'][:5],c['height']] for c in schema['conditions']])
    models=[];condition_numbers=[]
    for joint in range(6):
        kernels=[]
        for config in range(train_count):
            plus=np.flatnonzero((meta[:,0]==config)&(meta[:,1]==joint)&(meta[:,2]==1))[0]
            minus=np.flatnonzero((meta[:,0]==config)&(meta[:,1]==joint)&(meta[:,2]==-1))[0]
            # Deconvolve the actually applied +/- target schedules. This removes
            # the known 0.02 rad/frame slew limit from the step-response kernel.
            u=data['applied_target'][plus,:,joint]-data['applied_target'][minus,:,joint]
            du=np.diff(np.r_[0.,u]);matrix=np.tril(toeplitz(du))
            assert abs(du[0])>1e-6
            kernels.append(solve_triangular(matrix,data['post'][plus]-data['post'][minus],lower=True))
        X=contexts[:train_count]
        condition_numbers.append(float(np.linalg.cond(X)))
        models.append(np.linalg.lstsq(X,np.stack(kernels).reshape(train_count,-1),rcond=None)[0])
    models=np.stack(models)
    step_pred=[];step_true=[];step_ids=[]
    for i in np.flatnonzero(meta[:,0]>=train_count):
        config,joint,sign=meta[i].astype(int)
        kernel=(contexts[config]@models[joint]).reshape(H,28)
        dose=data['applied_target'][i,:,joint]-data['factual_applied_target'][i,:,joint]
        step_pred.append(fir_response(kernel,dose));step_true.append(data['post'][i]-data['factual'][i]);step_ids.append(i)
    step_pred=np.stack(step_pred);step_true=np.stack(step_true)
    waves=np.load(folder/'trajectory_clamps.npz');wm=waves['metadata'];module=core_module()
    wave_pred=[];wave_true=[];root_errors=[];ancestor_model_errors=[];ancestor_physx_errors=[]
    start=time.perf_counter()
    wave_ids=np.flatnonzero(wm[:,0]>=train_count)
    for i in wave_ids:
        config,joint=wm[i].astype(int)
        kernel=(contexts[config]@models[joint]).reshape(H,28)
        # The candidate command schedule is known; no counterfactual physical
        # state or response is used to construct this prediction.
        dose=-waves['command_delta'][i,:,joint]
        actual=waves['applied_target'][i]-waves['factual_applied_target'][i]
        root_errors.append(float(max(abs(actual[:,joint]-dose).max(),abs(actual[:,np.arange(6)!=joint]).max())))
        fact=waves['factual'][i][:,CHANNELS]
        delta,ancestor_error=phi_counterfactual(module,fact,waves['factual_pre'][i,0,:21].astype('float64'),kernel[:,CHANNELS],dose)
        wave_pred.append(delta);wave_true.append((waves['post'][i]-waves['factual'][i])[:,CHANNELS])
        ancestor_model_errors.append(ancestor_error)
        ancestor_physx_errors.append(float(abs(waves['pre'][i,0,:21]-waves['factual_pre'][i,0,:21]).max()))
    wave_pred=np.stack(wave_pred);wave_true=np.stack(wave_true)
    result=dict(seed=schema['seed'],configs=len(contexts),train_configs=list(range(train_count)),
        test_configs=list(range(train_count,len(contexts))),horizon_s=H/60,
        short_corpus_shape=list(core.shape)+[1],long_step_pairs=len(step_pred),trajectory_clamp_pairs=len(wave_pred),
        model='conditional signed FIR total response, 7 initial-context features; not full mechanism graph',
        counterfactual='unmodified node_clamp; schedule gate -> target deltas -> time-forward FIR response DAG; non-descendant lock off',
        prediction_type='retrospective conditional counterfactual; factual rollout observed; not free-running forecast',
        context_matrix_condition_max=max(condition_numbers),context_matrix_rank=int(np.linalg.matrix_rank(contexts[:train_count])),
        finite=bool(np.isfinite(core).all() and np.isfinite(wave_pred).all()),
        reset_null_max=float(abs(load('null_repeat.pt')).max()),
        moving_reset_null_max=float(abs(waves['null_repeat']).max()),
        core_state_clock_error=float(abs(pre[:,1:,:21]-core[:,:-1,:21]).max()),
        augmented_state_clock_error=float(abs(auxpre[:,1:]-auxpost[:,:-1]).max()),
        command_root_schedule_verification_error=max(root_errors),
        actual_initial_state_invariance_error=max(ancestor_physx_errors),
        model_ancestor_error_without_lock=max(ancestor_model_errors),
        upstream_calls=len(wave_pred),upstream_eval_wall_s=time.perf_counter()-start,
        source_sha256=schema.get('source_sha256'),asset_sha256=schema['follower_asset_sha256'],
        base_asset_sha256=schema.get('base_asset_sha256'),metrics={},per_joint={})
    for name,idx in [('position_m',slice(6,9)),('attitude_rad',slice(12,15)),('body_rate_rad_s',slice(15,18))]:
        result['metrics']['short_'+name]=score(step_pred[:,:8,idx],step_true[:,:8,idx])
        result['metrics']['long_step_'+name]=score(step_pred[:,:,idx],step_true[:,:,idx])
    for name,idx in [('position_m',slice(0,3)),('attitude_rad',slice(3,6)),('body_rate_rad_s',slice(6,9))]:
        result['metrics']['trajectory_'+name]=score(wave_pred[:,:,idx],wave_true[:,:,idx])
    for joint in range(6):
        selected=wm[wave_ids,1]==joint
        result['per_joint'][str(joint)]={name:score(wave_pred[selected,:,idx],wave_true[selected,:,idx])
            for name,idx in [('position_m',slice(0,3)),('attitude_rad',slice(3,6))]}
    gates=[]
    for prefix,threshold in [('short',.95),('long_step',.90),('trajectory',.90)]:
        for quantity in ['position_m','attitude_rad']:
            value=result['metrics'][prefix+'_'+quantity]['delta_R2']
            gates.append(value is not None and value>=threshold)
    for quantity,mae,mx in [('position_m',.0005,.005),('attitude_rad',.005,.03)]:
        metric=result['metrics']['trajectory_'+quantity];gates.extend([metric['MAE']<=mae,metric['max_error']<=mx])
    gates.extend([result['finite'],result['reset_null_max']<=1e-6,result['moving_reset_null_max']<=1e-6,
                  result['command_root_schedule_verification_error']<=1e-7,result['actual_initial_state_invariance_error']<=1e-7])
    result['engineering_gate_pass']=bool(all(gates))
    out.mkdir(parents=True,exist_ok=True)
    np.savez(out/'predictions.npz',step_prediction=step_pred,step_truth=step_true,step_ids=step_ids,
        trajectory_prediction=wave_pred,trajectory_truth=wave_true,trajectory_metadata=wm[wave_ids],models=models)
    np.savez(out/'calibrated_model.npz',models=models,output_channels=CHANNELS,horizon_steps=H,
             context_min=contexts[:train_count,1:].min(0),context_max=contexts[:train_count,1:].max(0))
    (out/'report.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    fig,axes=plt.subplots(3,2,figsize=(11,8),layout='constrained')
    i=next(i for i,m in enumerate(wm[wave_ids]) if m[1]==1)
    t=(np.arange(H)+1)/60
    for axis in range(3):
        for column,offset,scale,unit in [(0,0,1000,'mm'),(1,3,180/np.pi,'deg')]:
            ax=axes[axis,column];ax.plot(t,wave_true[i,:,axis+offset]*scale,label='PhysX intervention delta')
            ax.plot(t,wave_pred[i,:,axis+offset]*scale,'--',label='CausalPhi reduced-model delta')
            ax.set(xlabel='Time [s]',ylabel=unit,title=('Position ' if column==0 else 'Attitude ')+'xyz'[axis]);ax.legend(fontsize=7);ax.grid(alpha=.2)
    fig.savefig(out/'trajectory_validation.png',dpi=170);plt.close(fig)
    print(json.dumps(dict(seed=result['seed'],pass_gate=result['engineering_gate_pass'],metrics=result['metrics']),indent=2),flush=True)
    return result

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',type=Path,default=ROOT/'results/causal_yaw90_e2')
    args=parser.parse_args();torch.set_num_threads(2)
    reports=[]
    for seed in [1106,1107,1108]:reports.append(evaluate(args.root/f'seed_{seed}',args.root/f'analysis_{seed}'))
    assert len({r['asset_sha256'] for r in reports})==1
    assert len({json.dumps(r['source_sha256'],sort_keys=True) for r in reports})==1
    combined=dict(all_seed_gates_pass=all(r['engineering_gate_pass'] for r in reports),seeds=reports,
        limitations=['no full direct graph claim','no contact','no actual-angle hard clamp','1 second, small-amplitude, seen workspace range only'])
    (args.root/'E2_report.json').write_text(json.dumps(combined,indent=2),encoding='utf-8')

if __name__=='__main__':main()
