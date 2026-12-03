"""W1 integrated read-only world-model episode with raw-stream W6 diagnostics.

Use the original E2 regime explicitly: not the new geometry_velocity regime.
The monitor never receives paired differences or changes the controller.
"""
from pathlib import Path
import ast,copy,hashlib,json,time
import numpy as np
import torch
from rolling_spectral_monitor import RollingSpectralMonitor,batch_estimate

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'results/world_model_w1w6_v1'

def run(c):
    import __main__ as m
    from analyze_causal_yaw90_e2 import CHANNELS,core_module,phi_counterfactual,score
    assert m.ARGS.thrust_model=='baseline010' and m.ARGS.hover_controller=='v3'
    assert not m.ARGS.physical_grasp and m.ARGS.tool_tracking=='legacy'
    out=Path(m.ARGS.causal_output);out.mkdir(parents=True,exist_ok=True)
    if (out/'episode.npz').exists():raise RuntimeError('Refusing overwrite')
    source_sha={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in ['teleop_m1.py','causal_world_episode.py','rolling_spectral_monitor.py','hover_ctrl_v2.py','teleop_sources.py','teleop_gripper.py']}
    contract=json.loads((ROOT/'results/causal_yaw90_e2/model_contract.json').read_text())
    node=next(n for n in ast.parse((ROOT/'teleop_m1.py').read_text(encoding='utf-8')).body if isinstance(n,ast.ClassDef) and n.name=='FlightController')
    current_ast_sha=hashlib.sha256(ast.dump(node,include_attributes=False).encode()).hexdigest()
    # The only new controller branch is inactive for the explicitly selected
    # legacy regime. Verify specialization against the exact old class hash;
    # never edit the running controller or simply waive a mismatched contract.
    class LegacyOnly(ast.NodeTransformer):
        def visit_If(self,n):
            if ast.dump(n.test)==ast.dump(ast.parse("ARGS.tool_tracking == 'geometry_velocity'",mode='eval').body):return []
            return self.generic_visit(n)
    specialized=LegacyOnly().visit(copy.deepcopy(node))
    legacy_ast_sha=hashlib.sha256(ast.dump(specialized,include_attributes=False).encode()).hexdigest()
    assert legacy_ast_sha==contract['controller_ast_sha256'],'Legacy controller specialization mismatch'
    assert hashlib.sha256(Path(m.FOLLOWER_ASSET).read_bytes()).hexdigest()==contract['asset_sha256']
    base_asset=Path(m.BASE)/'assets/mounted_arl_so101_down.usd'
    assert hashlib.sha256(base_asset.read_bytes()).hexdigest()==contract['base_asset_sha256']
    for name in ['hover_ctrl_v2.py','teleop_sources.py','teleop_gripper.py']:
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==contract['training_source_sha256'][name]
    robot,flight,sink=c['follower'],c['flight'],c['sink'];ids=c['follower_ids'];q=c['leader_home'].copy();c['gripper_channel'].g=.5
    rng=np.random.default_rng(m.ARGS.causal_seed);q[:5]+=rng.uniform(-1,1,5)*[.10,.10,.10,.10,.15]
    q[:]=np.clip(q,c['follower_limits'][:,0]+.02,c['follower_limits'][:,1]-.02)
    height=float(rng.uniform(1.15,1.65));flight.ref[:]=[0,0,height];flight.ref_velocity[:]=0.
    monitor=RollingSpectralMonitor();stream=[];windows=[];phase='setup';monitoring=True
    def physical():
        pos=robot.data.root_pos_w.torch[0].numpy();quat=robot.data.root_quat_w.torch
        R=m.rotation_matrix(quat)[0];mass=robot.data.body_mass.torch[0]
        com=(robot.data.body_com_pos_w.torch[0]*mass[:,None]).sum(0)/mass.sum()
        body_rate=(R.T@robot.data.root_ang_vel_w.torch[0]).numpy()
        return np.r_[robot.data.joint_pos.torch[0,ids].numpy(),pos,robot.data.root_lin_vel_w.torch[0].numpy(),m.q2e(quat)[0].numpy(),body_rate,(R.T@(com-robot.data.root_pos_w.torch[0])).numpy()]
    def tick():
        pre=physical();u=np.r_[q[:5],c['gripper_channel'].angle(c['gripper_channel'].g),flight.ref,flight.ref_velocity]
        c['set_leader_target'](q);status=c['physics_step'](c['source_sample'](q));post=physical();tel=flight.telemetry[-1]
        result=np.r_[post,tel[9:12],tel[15:19]]
        if monitoring:
            item=monitor.update(pre[6:18],u,post[6:18]);item['phase']=phase;windows.append(item)
            stream.append((pre[6:18],u,post[6:18],np.r_[flight.last_scale,flight.last_delta_peak,tel[15:19],pre[17]],phase))
        if c['status_label'] is not None:
            value=windows[-1]['rho'] if windows else None
            c['status_label'].text='World model shadow | '+phase+' | rho '+('warmup' if value is None else '%.3f'%value)+' | UNVALIDATED / no action'
        return result,pre,status.target.copy()
    def snapshot():
        return robot.data.root_state_w.torch.clone(),robot.data.joint_pos.torch.clone(),robot.data.joint_vel.torch.clone(),{k:copy.deepcopy(v) for k,v in flight.__dict__.items() if k not in ['robot','apply','telemetry']},sink.last_target.copy()
    def restore(s):
        robot.write_root_state_to_sim(s[0].clone());robot.write_joint_state_to_sim(s[1].clone(),s[2].clone())
        for k,v in s[3].items():flight.__dict__[k]=copy.deepcopy(v)
        sink.last_target=s[4].copy();c['scene'].update(0.)
    for _ in range(480):tick()
    phase='fly 30 mm'
    for i in range(180):
        flight.ref[0]=.03*(3*((i+1)/180)**2-2*((i+1)/180)**3);tick()
    phase='settle'
    for _ in range(480):tick()
    phase='static acceptance'
    for _ in range(300):tick()
    saved=snapshot();home=q.copy();times=np.arange(60)/60
    commands=np.tile(home,(60,1));commands[:,:5]+=.02*np.sin(2*np.pi*times[:,None]*[.5,.7,.6,.8,.4])
    def replay(clamp=None,record=False):
        nonlocal monitoring,phase
        restore(saved);monitoring=record;phase='multi-joint motion'
        rows=[]
        for command in commands:
            q[:]=command
            if clamp is not None:q[clamp]=home[clamp]
            rows.append(tick())
        q[:]=home
        return tuple(np.array([r[j] for r in rows]) for j in range(3))
    factual=replay(record=True);repeat=replay();counter=replay(clamp=1)
    models=np.load(ROOT/'results/harness_integration_audit/shadow_seed_1106/predictions.npz')
    context=np.r_[1.,home[:5],height];joint=1
    torch.set_num_threads(2);module=core_module()
    # Module loading and file I/O are cold-start costs, timed separately.
    start=time.perf_counter();kernel=(context@models['models'][joint]).reshape(60,28)
    kernel[:,~models['masks'][joint]]=0.
    # This schedule is known before the counterfactual physical rollout.
    # Protected commands are used only to verify that no slew/clamp changed it.
    delta=home[joint]-commands[:,joint]
    schedule_error=float(abs((counter[2][:,joint]-factual[2][:,joint])-delta).max())
    assert schedule_error<1e-7
    prediction,ancestor=phi_counterfactual(module,factual[0][:,CHANNELS],factual[1][0],kernel[:,CHANNELS],delta)
    penalty=np.eye(25)*1e-4;penalty[-1,-1]=1e-8
    monitor_W=np.linalg.solve(monitor.xx+penalty,monitor.xy)
    hot_rho=float(np.max(np.abs(np.linalg.eigvals(monitor_W[:12]))))
    hot=time.perf_counter()-start
    truth=(counter[0]-factual[0])[:,CHANNELS]
    pre=np.array([r[0] for r in stream]);inputs=np.array([r[1] for r in stream]);post=np.array([r[2] for r in stream]);diag=np.array([r[3] for r in stream]);phases=np.array([r[4] for r in stream])
    comparisons=[]
    for j,item in enumerate(windows):
        if item['rho'] is not None:
            offline=batch_estimate(pre[j-59:j+1],inputs[j-59:j+1],post[j-59:j+1]);comparisons.append(abs(offline-item['rho']))
    static=phases=='static acceptance';latencies=np.array([item['latency_ms'] for item in windows if item['rho'] is not None])
    report=dict(seed=m.ARGS.causal_seed,context=context.tolist(),mask_channels_per_joint=models['masks'].sum(1).tolist(),
        position=score(prediction[None,:,:3],truth[None,:,:3]),attitude=score(prediction[None,:,3:6],truth[None,:,3:6]),
        null_max=float(abs(repeat[0]-factual[0]).max()),ancestor_max=ancestor,hot_pipeline_s=hot,hot_raw_spectrum=hot_rho,
        raw_monitor=dict(windows=len(comparisons),rho_batch_max_difference=float(max(comparisons)),p50_ms=float(np.median(latencies)),p99_ms=float(np.percentile(latencies,99)),max_ms=float(latencies.max()),
            insufficient_fraction=float(np.mean([w['status']=='INSUFFICIENT_EXCITATION' for w in windows if w['rho'] is not None])),
            candidate_fraction=float(np.mean([w['consecutive_candidate'] for w in windows if w['rho'] is not None])),
            static_candidate_fraction=float(np.mean([w['consecutive_candidate'] for w in windows if w['phase']=='static acceptance'])),
            status='UNVALIDATED raw VARX spectrum, not inherited paired-difference E3 operator',control_action=False),
        static=dict(scale_min=float(diag[static,0].min()),delta_peak_N=float(diag[static,1].max()),raw_wz_peak=float(abs(diag[static,6]).max()),
            altitude_peak_mm=float(abs(post[static,2]-height).max()*1000),tilt_peak_deg=float(np.linalg.norm(post[static,6:8],axis=1).max()*180/np.pi)),
        contract_verified=True,current_controller_ast_sha=current_ast_sha,legacy_specialized_ast_sha=legacy_ast_sha,
        source_sha256=source_sha,asset_sha256=contract['asset_sha256'],base_asset_sha256=contract['base_asset_sha256'],
        planned_schedule_verification_max=schedule_error,controller_changed=False,physical_contact=False)
    report['gates']=dict(prediction=report['position']['delta_R2']>=.9 and report['attitude']['delta_R2']>=.9,
        null=report['null_max']<1e-6,hot_pipeline=hot<1.,window_match=report['raw_monitor']['rho_batch_max_difference']<.05,
        window_latency=report['raw_monitor']['p99_ms']<10,
        static=report['static']['scale_min']>=.95 and report['static']['delta_peak_N']<3 and report['static']['raw_wz_peak']<.02)
    np.savez(out/'episode.npz',pre=pre,inputs=inputs,post=post,diagnostics=diag,phases=phases,factual=factual[0],counterfactual=counter[0],prediction_delta=prediction,truth_delta=truth,kernel=kernel,masks=models['masks'])
    (out/'monitor.json').write_text(json.dumps(windows,indent=2));(out/'report.json').write_text(json.dumps(report,indent=2))
    restore(saved);q[:]=home;flight.ref_velocity[:]=0.
    if c['status_label'] is not None:
        c['gui_targets'][:]=home
        for j,model in enumerate(c['gui_models']):model.set_value(float(home[j] if j<5 else c['gripper_channel'].g))
        from causal_world_view import show
        show(c,out)
    m.log('World model integrated episode '+json.dumps(report))
