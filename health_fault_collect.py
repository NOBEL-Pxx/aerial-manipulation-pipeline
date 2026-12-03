"""Matched single-motor efficacy interventions under one fixed plant model.

Fault gains and effective motors are LABEL/PROVENANCE ONLY. Neither monitor
nor healthy-reference predictor receives them. Extra test wrenches are known
excitation signals, not claimed to represent calibrated wind speeds.
"""
from pathlib import Path
import copy,json,hashlib,ast
import numpy as np
import torch

ROOT=Path(__file__).resolve().parent
DT=1/60

def run(c):
    import __main__ as m
    assert m.ARGS.thrust_model=='baseline010' and m.ARGS.hover_controller=='v3'
    assert m.ARGS.tool_tracking=='geometry_velocity' and m.ARGS.physical_grasp and m.ARGS.causal_calibration_only
    out=Path(m.ARGS.causal_output);out.mkdir(parents=True,exist_ok=True)
    seeds=[int(s) for s in m.ARGS.health_seeds.split(',')]
    excitation_scale=float(m.ARGS.health_excitation_scale)
    assert 0<excitation_scale<=1
    files=['teleop_m1.py','health_fault_collect.py','hover_ctrl_v2.py','thrust_models.py']
    source_sha={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in files}
    node=next(n for n in ast.parse((ROOT/'teleop_m1.py').read_text(encoding='utf8')).body if isinstance(n,ast.ClassDef) and n.name=='FlightController')
    controller_sha=hashlib.sha256(ast.dump(node,include_attributes=False).encode()).hexdigest()
    robot,flight,sink=c['follower'],c['flight'],c['sink'];ids=c['follower_ids'];q=c['leader_home'].copy();q[4]=np.pi/2
    channel=c['gripper_channel'];channel.g=1.
    A=flight.allocation.numpy().copy();original_apply=flight.apply
    injection={'active':False,'gain':1.,'motor':0,'probe':np.zeros(6),'last':None}
    def apply():
        result=original_apply();nominal=flight.telemetry[-1][15:19].copy();effective=nominal.copy()
        if injection['active']:effective[injection['motor']]*=injection['gain']
        dw=A@(effective-nominal);probe=injection['probe']
        force=np.array([probe[0],probe[1],probe[2]+dw[0]],dtype='float32')
        torque=(probe[3:]+dw[1:]).astype('float32')
        robot.permanent_wrench_composer.add_forces_and_torques_index(
            forces=torch.from_numpy(force.reshape(1,1,3)),torques=torch.from_numpy(torque.reshape(1,1,3)),
            body_ids=(0,),env_ids=flight.env0,is_global=False)
        injection['last']=(nominal,effective)
        return result
    flight.apply=apply
    def state():
        quat=robot.data.root_quat_w.torch
        return np.r_[robot.data.root_pos_w.torch[0].numpy(),robot.data.root_lin_vel_w.torch[0].numpy(),
            m.q2e(quat)[0].numpy(),m.world_to_body(quat,robot.data.root_ang_vel_w.torch)[0].numpy()]
    def tick():
        pre=state();joint=robot.data.joint_pos.torch[0,ids[:5]].numpy().copy();dq=robot.data.joint_vel.torch[0,ids[:5]].numpy().copy()
        R=m.rotation_matrix(robot.data.root_quat_w.torch)[0].numpy().copy()
        inputs=np.r_[q[:5],flight.ref.copy(),flight.ref_velocity.copy(),injection['probe']]
        c['set_leader_target'](q);status=c['physics_step'](c['source_sample'](q));post=state()
        nominal,effective=injection['last'];wrench=A@nominal
        # Healthy linear reference model uses only pre-state and known nominal
        # command/probe information. No realized efficacy or fault schedule.
        features=np.r_[pre,joint,dq,nominal,injection['probe'],R@np.array([0.,0.,wrench[0]])]
        return pre,inputs,post,features,np.r_[nominal,effective,flight.last_scale,flight.last_delta_peak],status.target.copy()
    def snapshot():
        return (robot.data.root_state_w.torch.clone(),robot.data.joint_pos.torch.clone(),robot.data.joint_vel.torch.clone(),
            {k:copy.deepcopy(v) for k,v in flight.__dict__.items() if k not in ['robot','apply','telemetry']},sink.last_target.copy())
    def restore(s):
        robot.write_root_state_to_sim(s[0].clone());robot.write_joint_state_to_sim(s[1].clone(),s[2].clone())
        for k,v in s[3].items():flight.__dict__[k]=copy.deepcopy(v)
        sink.last_target=s[4].copy();c['scene'].update(0.)
    try:
        for seed in seeds:
            folder=out/f'seed_{seed}';folder.mkdir(exist_ok=True)
            if (folder/'corpus.npz').exists():raise RuntimeError('Refusing overwrite')
            rng=np.random.default_rng(seed);home=c['leader_home'].copy();home[4]=np.pi/2;home[:5]+=rng.uniform(-.003,.003,5);q[:]=home
            origin=np.array([0.,0.,rng.uniform(1.25,1.4)]);flight.ref[:]=origin;flight.ref_velocity[:]=0.
            injection.update(active=False,gain=1.,probe=np.zeros(6))
            for _ in range(480):tick()
            saved=snapshot();N=1440;t=np.arange(N)*DT;envelope=np.minimum(t/2,1.)
            def filtered_random(width,dimensions,amplitude):
                raw=rng.uniform(-1,1,(N+width-1,dimensions))
                filtered=np.stack([np.convolve(raw[:,j],np.ones(width)/width,mode='valid') for j in range(dimensions)],axis=1)
                filtered/=np.maximum(abs(filtered).max(0),1e-12)
                return filtered*np.asarray(amplitude)
            joint_plan=home[:5]+filtered_random(5,5,[.025]*5)*envelope[:,None]*excitation_scale
            refs=origin+filtered_random(31,3,[.006,.006,.004])*envelope[:,None]*excitation_scale
            velocities=np.gradient(refs,DT,axis=0)
            probe=np.repeat(rng.uniform(-1,1,(N//3+1,6)),3,axis=0)[:N]*np.array([.04,.04,.04,.006,.006,.006])*envelope[:,None]*excitation_scale
            onset=float(rng.uniform(7,9));motor=int(rng.integers(0,4));results=[];aborts=[]
            gains=[1.,1.] if m.ARGS.health_healthy_only else [1.,1.,.8,.6]
            for gain in gains:
                restore(saved);trace=[];aborted=False
                for i in range(N):
                    q[:5]=joint_plan[i];flight.ref[:]=refs[i];flight.ref_velocity[:]=velocities[i]
                    injection.update(active=t[i]>=onset and gain<1,gain=gain,motor=motor,probe=probe[i])
                    row=tick();trace.append(row)
                    # Independently observable physical envelope; never rho.
                    if np.linalg.norm(row[2][6:8])>np.deg2rad(15) or np.linalg.norm(row[2][:3]-origin)>.4:
                        aborted=True;break
                    if c['status_label'] is not None and i%30==0:
                        c['status_label'].text='Labeled health corpus | gain %.2f | t %.1fs | monitoring only'%(gain,t[i])
                results.append(tuple(np.asarray([r[j] for r in trace]) for j in range(6)));aborts.append(aborted)
            n0=min(len(results[0][2]),len(results[1][2]));null=float(abs(results[0][2][:n0]-results[1][2][:n0]).max())
            data={}
            for name,result in zip(['normal','repeat','gain080','gain060'],results):
                for j,column in enumerate(['pre','input','post','features','actuation','applied']):data[name+'_'+column]=result[j]
            np.savez(folder/'corpus.npz',**data)
            schema=dict(seed=seed,dt=DT,duration_s=24,onset_s=onset,motor=motor,home=home.tolist(),origin=origin.tolist(),
                case_gains=gains,excitation_scale=excitation_scale,aborted=aborts,null_repeat_max=null,
                state='world position3 velocity3 Euler3 body_rate3',
                input='joint_target5 reference_position3 reference_velocity3 known_body_probe_force3 torque3',
                features='pre_state12 actual_joint5 actual_joint_velocity5 nominal_motor4 known_probe6 rotated_nominal_force3',
                actuation='nominal_motor4 effective_motor4 scale delta_peak',
                labels='gain and onset from intervention schedule; physical performance independently measured; effective motors excluded from predictor inputs',
                physical_model='fixed baseline010 A, mass, geometry, controller; only labeled motor efficacy changes',
                A=A.tolist(),controller_ast_sha256=controller_sha,source_sha256=source_sha,
                asset_sha256=hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest())
            (folder/'schema.json').write_text(json.dumps(schema,indent=2));m.log('Labeled health seed=%d null=%.3g abort=%s'%(seed,null,aborts))
            restore(saved);q[:]=home;flight.ref_velocity[:]=0.;injection.update(active=False,probe=np.zeros(6))
        if c['status_label'] is not None and not m.ARGS.health_healthy_only:
            c['gui_targets'][:]=q
            for j,model in enumerate(c['gui_models']):model.set_value(float(q[j] if j<5 else channel.g))
            if m.ARGS.health_view_v3:
                from health_fault_view_v3 import show
            else:
                from health_fault_view import show
            show(c,out)
    finally:
        injection.update(active=False,probe=np.zeros(6));flight.apply=original_apply
