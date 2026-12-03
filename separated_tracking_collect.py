"""Crossed target/reference interventions; no changes to the flight controller.

Per configuration: A=(q_A,r_A), B=(q_B,r_A), C=(q_A,r_B), D=(q_B,r_B).
The five q_B plans each clamp one target, not the physical joint.
Three independent smooth reference probes identify a bounded action correction.
All branches start at the same saved physical AND controller state.
"""
from pathlib import Path
import copy, json, hashlib
import numpy as np
from tool_kinematics import evaluate, jacobian

ROOT=Path(__file__).resolve().parent
DT=1/60

def plans(condition, clamp=None):
    home=np.asarray(condition['home']);a=np.asarray(condition['amplitude']);f=np.asarray(condition['frequency']);phase=np.asarray(condition['phase'])
    t=np.arange(60)*DT
    def value(t):
        t=np.clip(t,0,1)
        v=home[:5]+a*np.sin(np.pi*t[:,None])**2*np.sin(2*np.pi*t[:,None]*f+phase)
        if clamp is not None:v[:,clamp]=home[clamp]
        return v
    q=value(t).astype(np.float32)
    dq=(value(t+1e-5)-value(t-1e-5))/2e-5
    fk=np.load(ROOT/'results/yaw90_kinematic_v3/fk_model.npz')
    ref=np.asarray(condition['tool_target'])-evaluate(q,fk['center'],fk['weights'])
    vel=np.array([-jacobian(qi,fk['center'],fk['weights'])@di for qi,di in zip(q,dq)])
    return np.c_[q,ref,vel]

def basis():
    t=np.arange(60)*DT
    return np.sin(np.pi*t)**2, np.pi*np.sin(2*np.pi*t)

def context(condition):
    phase=np.asarray(condition['phase'])
    return np.r_[np.asarray(condition['home'])[:5],condition['height'],condition['amplitude'],condition['frequency'],np.sin(phase),np.cos(phase)]

def run(c):
    import __main__ as m
    assert m.ARGS.tool_tracking=='geometry_velocity' and m.ARGS.causal_calibration_only
    out=Path(m.ARGS.causal_output);out.mkdir(parents=True,exist_ok=True)
    if (out/'factorial.npz').exists():raise RuntimeError('Refusing overwrite')
    robot,flight,sink=c['follower'],c['flight'],c['sink'];ids=c['follower_ids'];q=c['leader_home'].copy()
    c['gripper_channel'].g=1.
    tool_measure=None
    def state():
        return np.r_[robot.data.root_pos_w.torch[0].numpy(),robot.data.root_lin_vel_w.torch[0].numpy(),
          m.q2e(robot.data.root_quat_w.torch)[0].numpy(),m.world_to_body(robot.data.root_quat_w.torch,robot.data.root_ang_vel_w.torch)[0].numpy(),
          robot.data.joint_pos.torch[0,ids[:5]].numpy(),robot.data.joint_vel.torch[0,ids[:5]].numpy(),
          flight.zi,flight.xi_x,flight.xi_y,flight.filtered_rate[0].numpy(),sink.last_target[:5]]
    def tick():
        before=state();u=np.r_[q[:5],flight.ref.copy(),flight.ref_velocity.copy()]
        c['set_leader_target'](q);status=c['physics_step'](c['source_sample'](q))
        result=(before,state(),u,np.r_[status.target[:5],flight.last_scale,flight.telemetry[-1][15:19]])
        return result+(tool_measure.read(),) if tool_measure is not None else result
    def snapshot():
        return (robot.data.root_state_w.torch.clone(),robot.data.joint_pos.torch.clone(),robot.data.joint_vel.torch.clone(),
          {k:copy.deepcopy(v) for k,v in flight.__dict__.items() if k not in ['robot','apply','telemetry']},sink.last_target.copy())
    def restore(s):
        robot.write_root_state_to_sim(s[0].clone());robot.write_joint_state_to_sim(s[1].clone(),s[2].clone())
        for k,v in s[3].items():flight.__dict__[k]=copy.deepcopy(v)
        sink.last_target=s[4].copy();c['scene'].update(0.)
    def rollout(s,inputs):
        restore(s);trace=[]
        for u in inputs:
            q[:5]=u[:5];flight.ref[:]=u[5:8];flight.ref_velocity[:]=u[8:11];trace.append(tick())
        return tuple(np.array([r[j] for r in trace]) for j in range(len(trace[0])))
    rng=np.random.default_rng(m.ARGS.causal_seed);conditions=[];factorial=[];probes=[];null=[];checks=[];policy=[]
    fk=np.load(ROOT/'results/yaw90_kinematic_v3/fk_model.npz');b,bd=basis()
    evaluator=None
    if m.ARGS.corrector_evaluate:
        from train_separated_corrector import FrozenCorrector
        from action_tool_metrology import ToolPoint
        evaluator=FrozenCorrector(Path(m.ARGS.corrector_evaluate))
        tool_measure=ToolPoint(c)
    for config in range(m.ARGS.causal_configs):
        home=c['leader_home'].copy();home[4]=np.pi/2;home[:5]+=rng.uniform(-.003,.003,5);q[:]=home
        flight.ref[:]=[0,0,rng.uniform(1.25,1.4)];flight.ref_velocity[:]=0.
        for _ in range(480):tick()
        saved=snapshot()
        condition=dict(config=config,home=home.tolist(),height=float(flight.ref[2]),
            tool_target=(flight.ref+evaluate(home[:5],fk['center'],fk['weights'])[0]).tolist(),
            amplitude=rng.uniform(.015,.03,5).tolist(),frequency=rng.uniform(.25,.65,5).tolist(),phase=rng.uniform(0,2*np.pi,5).tolist())
        conditions.append(condition);a=plans(condition);A=rollout(saved,a)
        if evaluator is not None:
            results={'baseline':A}
            coefficients={}
            for variant in ['ordinary','causal','shuffled','reference_only']:
                coefficient=evaluator.predict(condition,A[0][0],variant);coefficients[variant]=coefficient.tolist()
                corrected=a.copy();corrected[:,5:8]+=b[:,None]*coefficient;corrected[:,8:11]+=bd[:,None]*coefficient
                results[variant]=rollout(saved,corrected)
            policy.append((results,coefficients))
        else:
            null.append(rollout(saved,a)[1]-A[1]);joints=[]
            for joint in range(5):
                d=plans(condition,joint);bu=a.copy();bu[:,:5]=d[:,:5];cu=a.copy();cu[:,5:]=d[:,5:]
                B=rollout(saved,bu);C=rollout(saved,cu);D=rollout(saved,d)
                checks.append([float(abs(bu[:,5:]-a[:,5:]).max()),float(abs(cu[:,:5]-a[:,:5]).max()),float(abs(B[0][0]-A[0][0]).max())])
                joints.append((A,B,C,D))
            factorial.append(joints);perturb=[]
            for axis in range(3):
                u=a.copy();u[:,5+axis]+=.001*b;u[:,8+axis]+=.001*bd
                perturb.append(rollout(saved,u))
            probes.append(perturb)
        restore(saved);q[:]=home;flight.ref_velocity[:]=0.
        m.log('Separated interventions config=%d/%d'%(config+1,m.ARGS.causal_configs))
    schema=dict(seed=m.ARGS.causal_seed,conditions=conditions,dt=DT,branches=['A joint+ref factual','B joint clamp / ref fixed','C joint fixed / ref regenerated','D both changed'],
        input='q_target5 ref_position3 ref_velocity3',state='position3 velocity3 Euler3 body_rate3 joint5 joint_velocity5 integrators3 filtered_rate3 sink_target5',
        probe_m=.001,correction_bound_m=.003,clock='pre controller / post PhysX',
        source_sha256={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in ['teleop_m1.py','separated_tracking_collect.py','hover_ctrl_v2.py','tool_kinematics.py']},
        asset_sha256=hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest())
    if evaluator is None:
        data={name:np.asarray([[[branch[i] for branch in joint] for joint in conf] for conf in factorial]) for i,name in enumerate(['pre','post','input','applied'])}
        data.update({f'probe_{name}':np.asarray([[branch[i] for branch in conf] for conf in probes]) for i,name in enumerate(['pre','post','input','applied'])})
        np.savez(out/'factorial.npz',**data,null=np.asarray(null),checks=np.asarray(checks))
    else:
        data={v+'_'+name:np.array([row[0][v][i] for row in policy]) for v in ['baseline','ordinary','causal','shuffled','reference_only'] for i,name in enumerate(['pre','post','input','applied','tool'])}
        np.savez(out/'policy_rollouts.npz',**data)
        (out/'coefficients.json').write_text(json.dumps([row[1] for row in policy],indent=2))
        schema['measured_tool_local']=tool_measure.local.tolist()
        schema['action_checkpoint_sha256']={path.name:hashlib.sha256(path.read_bytes()).hexdigest() for path in Path(m.ARGS.corrector_evaluate).glob('*.pt')}
    (out/'schema.json').write_text(json.dumps(schema,indent=2),encoding='utf-8')
    if c['status_label'] is not None:
        c['status_label'].text='Independent joint / reference interventions complete | no contact'
        c['gui_targets'][:]=q
        for i,model in enumerate(c['gui_models']):model.set_value(float(q[i] if i<5 else c['gripper_channel'].g))
