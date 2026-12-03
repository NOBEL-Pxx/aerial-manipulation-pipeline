"""New-baseline paired do(command) experiments, including regenerated p/v refs."""
from pathlib import Path
import copy,json,hashlib
import numpy as np
from tool_kinematics import evaluate,jacobian

def run(c):
    import __main__ as m
    assert m.ARGS.tool_tracking=='geometry_velocity' and m.ARGS.causal_calibration_only
    p=Path(m.ARGS.causal_output);p.mkdir(parents=True,exist_ok=True)
    if (p/'pairs.npz').exists():raise RuntimeError('Refusing overwrite')
    robot,flight,sink=c['follower'],c['flight'],c['sink'];ids=c['follower_ids'];channel=c['gripper_channel'];dt=1/60
    fk=np.load(Path(__file__).parent/'results/yaw90_kinematic_v3/fk_model.npz')
    q=c['leader_home'].copy();q[4]=np.pi/2;channel.g=1.
    def state():
        return np.r_[robot.data.root_pos_w.torch[0].numpy(),robot.data.root_lin_vel_w.torch[0].numpy(),
          m.q2e(robot.data.root_quat_w.torch)[0].numpy(),m.world_to_body(robot.data.root_quat_w.torch,robot.data.root_ang_vel_w.torch)[0].numpy(),
          robot.data.joint_pos.torch[0,ids[:5]].numpy(),robot.data.joint_vel.torch[0,ids[:5]].numpy(),
          flight.zi,flight.xi_x,flight.xi_y,flight.filtered_rate[0].numpy(),sink.last_target[:5]]
    def tick():
        before=state();u=np.r_[q[:5],flight.ref.copy(),flight.ref_velocity.copy()]
        c['set_leader_target'](q);status=c['physics_step'](c['source_sample'](q))
        return before,state(),u,np.r_[status.target[:5],flight.last_scale,flight.telemetry[-1][15:19]]
    def snapshot():
        return (robot.data.root_state_w.torch.clone(),robot.data.joint_pos.torch.clone(),robot.data.joint_vel.torch.clone(),
          {k:copy.deepcopy(v) for k,v in flight.__dict__.items() if k not in ['robot','apply','telemetry']},sink.last_target.copy())
    def restore(s):
        robot.write_root_state_to_sim(s[0].clone());robot.write_joint_state_to_sim(s[1].clone(),s[2].clone())
        for k,v in s[3].items():flight.__dict__[k]=copy.deepcopy(v)
        sink.last_target=s[4].copy();c['scene'].update(0.)
    rng=np.random.default_rng(m.ARGS.causal_seed);rows=[];nulls=[];meta=[];conditions=[]
    for config in range(m.ARGS.causal_configs):
        home=c['leader_home'].copy();home[4]=np.pi/2
        home[:5]+=rng.uniform(-.003,.003,5);q[:]=home
        flight.ref[:]=[0,0,rng.uniform(1.25,1.4)];flight.ref_velocity[:]=0.
        for _ in range(480):tick()
        saved=snapshot();target=flight.ref+evaluate(home[:5],fk['center'],fk['weights'])[0]
        amplitude=rng.uniform(.015,.03,5);frequency=rng.uniform(.25,.65,5);phase=rng.uniform(0,2*np.pi,5)
        def command(t,clamp):
            t=np.clip(t,0,1);value=home[:5]+amplitude*np.sin(np.pi*t)**2*np.sin(2*np.pi*frequency*t+phase)
            if clamp is not None:value[clamp]=home[clamp]
            return value
        def rollout(clamp):
            restore(saved);trace=[]
            for i in range(60):
                t=i*dt;q[:5]=command(t,clamp)
                derivative=(command(t+1e-5,clamp)-command(t-1e-5,clamp))/2e-5
                flight.ref[:]=target-evaluate(q[:5],fk['center'],fk['weights'])[0]
                flight.ref_velocity[:]=-jacobian(q[:5],fk['center'],fk['weights'])@derivative
                trace.append(tick())
            return tuple(np.array([r[j] for r in trace]) for j in range(4))
        factual=rollout(None);repeat=rollout(None);nulls.append(repeat[1]-factual[1])
        for joint in range(5):
            cf=rollout(joint);rows.append((factual,cf));meta.append([config,joint])
        conditions.append(dict(config=config,home=home.tolist(),height=float(saved[3]['ref'][2]),amplitude=amplitude.tolist(),frequency=frequency.tolist(),phase=phase.tolist()))
        restore(saved);q[:]=home;flight.ref_velocity[:]=0.
        m.log('匹配新基线配置=%d/%d null=%.3g'%(config+1,m.ARGS.causal_configs,abs(nulls[-1]).max()))
    np.savez(p/'pairs.npz',factual_pre=np.stack([r[0][0] for r in rows]),factual_post=np.stack([r[0][1] for r in rows]),
       factual_input=np.stack([r[0][2] for r in rows]),factual_applied=np.stack([r[0][3] for r in rows]),
       cf_pre=np.stack([r[1][0] for r in rows]),cf_post=np.stack([r[1][1] for r in rows]),cf_input=np.stack([r[1][2] for r in rows]),
       cf_applied=np.stack([r[1][3] for r in rows]),metadata=np.array(meta),null_repeat=np.array(nulls))
    schema=dict(seed=m.ARGS.causal_seed,conditions=conditions,state='position3 velocity3 Euler3 body_rate3 joint5 joint_velocity5 integrators3 filtered_rate3 sink_target5',
      input='joint_target5 reference_position3 reference_velocity3',clock='pre before controller update; post after physics step',
      intervention='one joint TARGET clamped; reference p/v regenerated with identical geometry law',gripper='open g=1, compliant drive, force regulation disabled',
      asset_sha256=hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest(),dt=dt,
      source_sha256={n:hashlib.sha256((Path(__file__).parent/n).read_bytes()).hexdigest() for n in ['teleop_m1.py','matched_tracking_collect.py','tool_kinematics.py','hover_ctrl_v2.py']})
    (p/'schema.json').write_text(json.dumps(schema,indent=2),encoding='utf-8')
    if c['status_label'] is not None:
        c['status_label'].text='Matched causal collection complete | regenerated position + velocity references'
        c['gui_targets'][:]=q
        for i,model in enumerate(c['gui_models']):model.set_value(float(q[i] if i<5 else channel.g))
