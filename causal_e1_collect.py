"""Instrument teleop, without changing FlightController equations.

Channels (fixed): 0:6 actual joints [rad], 6:9 root position world [m],
9:12 root velocity world [m/s], 12:15 Euler [rad], 15:18 body rates [rad/s],
18:21 CoM in body frame [m], 21:24 requested body torque [Nm],
24:28 allocated rotor forces [N]. Commands apply during (t-1,t]; states at t.
CoM is derived, so channels18:21 have no independent do intervention.
"""
import copy
import hashlib
import json
from pathlib import Path
import numpy as np
import torch

CHANNELS=[*['joint_'+x for x in ('pan','lift','elbow','wrist_flex','wrist_roll','gripper')],
          *['pos_'+x for x in 'xyz'],*['vel_'+x for x in 'xyz'],
          'roll','pitch','yaw',*['body_rate_'+x for x in 'xyz'],
          *['com_'+x for x in 'xyz'],*['torque_'+x for x in 'xyz'],
          *['rotor_'+str(i) for i in range(4)]]


def run(c):
    import __main__ as main
    out=Path(main.ARGS.causal_output) if main.ARGS.causal_output else Path(main.__file__).parent/'results'/'causal_e1'
    out.mkdir(exist_ok=True)
    if (out/'q_corpus.pt').exists():
        raise RuntimeError('Refusing to overwrite an existing causal corpus: '+str(out))
    robot,flight,sink=c['follower'],c['flight'],c['sink']
    scene=c['scene']; ids=c['follower_ids']; channel=c['gripper_channel']
    original_apply=flight.apply
    intervention={'channel':None,'active':False,'sign':1.}
    last={}
    long_horizon=max(8,main.ARGS.causal_long_horizon)
    aux_names=([f'joint_velocity_{i}' for i in range(6)]+['zi','xi_x','xi_y']+
               [f'filtered_rate_{i}' for i in range(3)]+[f'sink_last_target_{i}' for i in range(6)]+
               [f'reference_{a}' for a in 'xyz']+[f'reference_velocity_{a}' for a in 'xyz']+
               [f'root_quaternion_{a}' for a in 'xyzw']+['gripper_normalized','rate_filter_initialized'])
    def aux_state():
        rate=flight.filtered_rate
        return np.r_[robot.data.joint_vel.torch[0,ids].cpu().numpy(),
                     flight.zi,flight.xi_x,flight.xi_y,
                     np.zeros(3) if rate is None else rate[0].cpu().numpy(),sink.last_target,
                     flight.ref,flight.ref_velocity,robot.data.root_quat_w.torch[0].cpu().numpy(),
                     channel.g,float(rate is not None)].astype('float32')
    def state_vector(torque,motor):
        q=robot.data.root_quat_w.torch
        masses=robot.data.body_mass.torch[0]
        com=(robot.data.body_com_pos_w.torch[0]*masses[:,None]).sum(0)/masses.sum()
        pos=robot.data.root_pos_w.torch[0];R=main.rotation_matrix(q)[0]
        return np.r_[robot.data.joint_pos.torch[0,ids].cpu().numpy(),pos.cpu().numpy(),
            robot.data.root_lin_vel_w.torch[0].cpu().numpy(),main.q2e(q)[0].cpu().numpy(),
            (R.T@robot.data.root_ang_vel_w.torch[0]).cpu().numpy(),
            (R.T@(com-pos)).cpu().numpy(),torque,motor].astype('float32')
    def instrumented_apply():
        result=original_apply()
        row=flight.telemetry[-1].copy()
        motor=row[15:19].copy(); torque=row[9:12].copy()
        j=intervention['channel']
        if intervention['active'] and j is not None and j>=21:
            A=flight.allocation.numpy()
            if j<24:
                torque[j-21]+=.02*intervention['sign']
                delta=flight.allocation_pinv.numpy()@torque
                delta-=delta.mean()
                base=flight.last_collective/4
                limits=[1.]
                for d in delta:
                    if d>1e-9:limits.append((10-base)/d)
                    if d< -1e-9:limits.append((base-.1)/(-d))
                motor=base+max(0.,min(limits))*delta
            else:
                motor[j-24]=np.clip(motor[j-24]+.1*intervention['sign'],.1,10.)
            dw=A@(motor-row[15:19])
            robot.permanent_wrench_composer.add_forces_and_torques_index(
                forces=torch.tensor([[[0.,0.,float(dw[0])]]],dtype=torch.float32),
                torques=torch.tensor(dw[1:].reshape(1,1,3),dtype=torch.float32),
                body_ids=(0,),env_ids=flight.env0,is_global=False)
        last.update(motor=motor,torque=torque)
        last['pre']=state_vector(torque,motor)
        return result
    flight.apply=instrumented_apply
    target=c['leader_home'].copy()
    def tick():
        c['set_leader_target'](target)
        aux_pre=aux_state()
        status=c['physics_step'](c['source_sample'](target))
        last.update(aux_pre=aux_pre,aux_post=aux_state(),applied_target=status.target.copy())
        return state_vector(last['torque'],last['motor'])
    def rollout(steps=8):
        post=[];pre=[];auxpre=[];auxpost=[];applied=[]
        for _ in range(steps):
            post.append(tick());pre.append(last['pre'].copy())
            auxpre.append(last['aux_pre'].copy());auxpost.append(last['aux_post'].copy())
            applied.append(last['applied_target'].copy())
        last['rollout_aux']=(np.stack(auxpre),np.stack(auxpost),np.stack(applied))
        return np.stack(post),np.stack(pre)
    def snapshot():
        state={k:copy.deepcopy(v) for k,v in flight.__dict__.items()
               if k not in ('robot','apply','telemetry')}
        return (robot.data.root_state_w.torch.clone(),robot.data.joint_pos.torch.clone(),
                robot.data.joint_vel.torch.clone(),state,sink.last_target.copy())
    def restore(s):
        robot.write_root_state_to_sim(s[0].clone())
        robot.write_joint_state_to_sim(s[1].clone(),s[2].clone())
        for k,v in s[3].items():flight.__dict__[k]=copy.deepcopy(v)
        sink.last_target=s[4].copy()
        scene.update(0.)
    rng=np.random.default_rng(main.ARGS.causal_seed)
    raw=[]; factual=[]; metadata=[]; nulls=[]; conditions=[];pre_raw=[];pre_factual=[]
    aux_raw=[];aux_factual=[];aux_post_raw=[];aux_post_factual=[]
    long_raw=[];long_factual=[];long_meta=[];long_applied=[];long_factual_applied=[]
    trajectory_raw=[];trajectory_factual=[];trajectory_meta=[];trajectory_commands=[]
    trajectory_pre=[];trajectory_factual_pre=[];trajectory_null=[];trajectory_applied=[];trajectory_factual_applied=[]
    supported=[j for j in range(28) if not 18<=j<21]
    try:
        for scenario in range(main.ARGS.causal_configs):
            target=c['leader_home'].copy()
            if main.ARGS.causal_wrist_center is not None:target[4]=main.ARGS.causal_wrist_center
            target[:5]+=rng.uniform(-1,1,5)*np.array([.15,.15,.15,.15,.2])
            target=np.clip(target,c['follower_limits'][:,0]+.02,c['follower_limits'][:,1]-.02)
            channel.g=.5
            flight.ref[:]=[0.,0.,float(rng.uniform(1.05,1.75))]
            intervention.update(channel=None,active=False)
            for _ in range(480):tick()
            state=snapshot()
            conditions.append(dict(scenario=scenario,height=float(flight.ref[2]),target=target.tolist()))
            restore(state); b,bp=rollout(long_horizon);ba=last['rollout_aux']
            restore(state); b2,_=rollout(long_horizon)
            nulls.append(b2-b)
            for j,sign in [(j,s) for j in supported for s in ((1.,-1.) if main.ARGS.causal_signed else (1.,))]:
                if c['status_label'] is not None:
                    c['status_label'].text='Causal E1 | condition %d | intervention: %s | paired 8-step response'%(scenario+1,CHANNELS[j])
                restore(state)
                original_target=target.copy(); original_g=channel.g
                if j<6:
                    if j==5:channel.g=channel.normalized(channel.angle(original_g)+main.ARGS.causal_dose*sign)
                    else:target[j]+=main.ARGS.causal_dose*sign
                elif j<18:
                    root=state[0].clone()
                    if j<9:root[0,j-6]+=.005*sign
                    elif j<12:root[0,7+j-9]+=.02*sign
                    elif j<15:
                        axis=torch.zeros((1,3));axis[0,j-12]=.01*sign
                        dq=main.e2q(axis[:,0],axis[:,1],axis[:,2])
                        root[:,3:7]=main.qmul(root[:,3:7],dq)
                    else:
                        delta=torch.zeros(3);delta[j-15]=.02*sign
                        root[0,10:13]+=main.rotation_matrix(root[:,3:7])[0]@delta
                    robot.write_root_state_to_sim(root)
                    scene.update(0.)
                intervention.update(channel=j,active=True,sign=sign)
                trajectory=[];pretrajectory=[];auxpre=[];auxpost=[];applied=[]
                for t in range(long_horizon if j<6 else 8):
                    intervention['active']=t==0
                    trajectory.append(tick())
                    pretrajectory.append(last['pre'].copy())
                    auxpre.append(last['aux_pre'].copy());auxpost.append(last['aux_post'].copy());applied.append(last['applied_target'].copy())
                raw.append(np.stack(trajectory)[:8]);factual.append(b[:8])
                pre_raw.append(np.stack(pretrajectory)[:8]);pre_factual.append(bp[:8])
                aux_raw.append(np.stack(auxpre)[:8]);aux_factual.append(ba[0][:8])
                aux_post_raw.append(np.stack(auxpost)[:8]);aux_post_factual.append(ba[1][:8])
                if j<6:
                    long_raw.append(np.stack(trajectory));long_factual.append(b)
                    long_meta.append([scenario,j,sign])
                    long_applied.append(np.stack(applied));long_factual_applied.append(ba[2])
                metadata.append([scenario,j,sign])
                target[:]=original_target;channel.g=original_g
                intervention.update(channel=None,active=False)
            if main.ARGS.causal_trajectory_test and scenario>=max(0,main.ARGS.causal_configs-10):
                base_command=np.r_[target[:5],channel.angle(channel.g)]
                times=np.arange(long_horizon)*main.DT
                commands=base_command+(0.4*main.ARGS.causal_dose)*np.sin(2*np.pi*times[:,None]*np.array([.5,.7,.6,.8,.4,.9]))
                def replay(clamp):
                    restore(state);post=[];pres=[];applied_targets=[]
                    for command in commands:
                        requested=command.copy()
                        if clamp is not None:requested[clamp]=base_command[clamp]
                        target[:5]=requested[:5];channel.g=channel.normalized(requested[5])
                        post.append(tick());pres.append(last['pre'].copy())
                        applied_targets.append(last['applied_target'].copy())
                    target[:]=original_target;channel.g=original_g
                    return np.stack(post),np.stack(pres),np.stack(applied_targets)
                tf,tp,ta=replay(None);tn,_,_=replay(None);trajectory_null.append(tn-tf)
                for clamp in range(6):
                    tc,tcp,tca=replay(clamp)
                    trajectory_raw.append(tc);trajectory_factual.append(tf);trajectory_meta.append([scenario,clamp])
                    trajectory_commands.append(commands-base_command);trajectory_pre.append(tcp);trajectory_factual_pre.append(tp)
                    trajectory_applied.append(tca);trajectory_factual_applied.append(ta)
            restore(state)
            main.log('E1配置=%d/%d 样本=%d 重置空对照max=%.8g'
                     %(scenario+1,main.ARGS.causal_configs,len(raw),np.abs(nulls[-1]).max()))
        raw=torch.from_numpy(np.stack(raw))[...,None]
        factual=torch.from_numpy(np.stack(factual))[...,None]
        torch.save(raw,out/'q_corpus.pt')
        torch.save(raw-factual,out/'q_response.pt')
        torch.save(factual,out/'q_factual.pt')
        torch.save(torch.from_numpy(np.stack(pre_raw))[...,None],out/'q_pre.pt')
        torch.save(torch.from_numpy(np.stack(pre_factual))[...,None],out/'q_pre_factual.pt')
        torch.save(torch.from_numpy(np.stack(nulls)),out/'null_repeat.pt')
        torch.save(torch.from_numpy(np.stack(aux_raw)),out/'aux_pre.pt')
        torch.save(torch.from_numpy(np.stack(aux_factual)),out/'aux_pre_factual.pt')
        torch.save(torch.from_numpy(np.stack(aux_post_raw)),out/'aux_post.pt')
        torch.save(torch.from_numpy(np.stack(aux_post_factual)),out/'aux_post_factual.pt')
        np.savez(out/'long_steps.npz',post=np.stack(long_raw),factual=np.stack(long_factual),metadata=np.asarray(long_meta),
                 applied_target=np.stack(long_applied),factual_applied_target=np.stack(long_factual_applied))
        if trajectory_raw:
            np.savez(out/'trajectory_clamps.npz',post=np.stack(trajectory_raw),factual=np.stack(trajectory_factual),
                     metadata=np.asarray(trajectory_meta),command_delta=np.stack(trajectory_commands),
                     pre=np.stack(trajectory_pre),factual_pre=np.stack(trajectory_factual_pre),null_repeat=np.stack(trajectory_null),
                     applied_target=np.stack(trajectory_applied),factual_applied_target=np.stack(trajectory_factual_applied))
        np.save(out/'episode_metadata.npy',np.asarray(metadata))
        (out/'schema.json').write_text(json.dumps(dict(channels=CHANNELS,dt=main.DT,T=8,
            follower_asset=main.FOLLOWER_ASSET,
            follower_asset_sha256=hashlib.sha256(Path(main.FOLLOWER_ASSET).read_bytes()).hexdigest(),
            base_asset_sha256=hashlib.sha256((Path(main.BASE)/'assets/mounted_arl_so101_down.usd').read_bytes()).hexdigest(),
            source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                           [Path(main.__file__),Path(__file__),Path(__file__).with_name('hover_ctrl_v2.py'),
                            Path(__file__).with_name('teleop_sources.py'),Path(__file__).with_name('teleop_gripper.py')]},
            hover_controller=main.ARGS.hover_controller,
            aux_pre_channels=aux_names,aux_clock='before sink/controller update at s_t; commands in q_pre apply during [t,t+1)',
            missing_markov_state=['PhysX contact/constraint solver caches; no contact experiments in this corpus'],
            thrust_model=main.ARGS.thrust_model,allocation=flight.allocation.tolist(),
            shape=list(raw.shape),seed=main.ARGS.causal_seed,long_horizon_steps=long_horizon,unsupported_do_channels=[18,19,20],
            conditions=conditions,intervention_units=dict(joint_command_step_rad=float(main.ARGS.causal_dose),
            position_initial_delta_m=.005,velocity_initial_delta_m_s=.02,
            attitude_initial_delta_rad=.01,body_rate_initial_delta_rad_s=.02,
            requested_torque_one_tick_Nm=.02,rotor_one_tick_N=.1)),indent=2),encoding='utf-8')
        main.log('E1已保存 '+str(out)+' shape='+str(tuple(raw.shape)))
        if c['status_label'] is not None:
            c['status_label'].text='E1 collection complete | %d pairs | CoM observed, not independently intervened'%len(raw)
            from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
            from isaacsim.core.rendering_manager import ViewportManager
            import tempfile,shutil
            ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(1.3,-1.4,1.4),target=(.1,0.,.9))
            for _ in range(3):tick()
            screenshot=Path(tempfile.gettempdir())/'causal_e1_yaw90.png'
            capture_viewport_to_file(get_active_viewport(),str(screenshot))
            for _ in range(30):tick()
            if screenshot.exists():shutil.copy2(screenshot,out/'E1_view.png')
    finally:
        flight.apply=original_apply
