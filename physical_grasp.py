"""Free-flight grasp experiment. No attachment, collision toggles or pose resets."""
import os
import math
import numpy as np
from pathlib import Path
from gripper_metrology import rotation, FingerMetrology


def run(c):
    robot,scene,flight=c['follower'],c['scene'],c['flight']
    channel=c['gripper_channel']
    step=c['physics_step']; sample=c['source_sample']; log=c['log'] if 'log' in c else print
    import __main__ as main
    DT,BASE,ARGS=main.DT,main.BASE,main.ARGS
    log=main.log
    output=Path(ARGS.grasp_output) if ARGS.grasp_output else Path(BASE)
    output.mkdir(parents=True,exist_ok=True)
    guard=c.get('force_guard')
    compliant=guard is not None
    tag='physical_grasp_'+ARGS.grasp_control
    if ARGS.thrust_model!='baseline010':
        tag+='_'+ARGS.thrust_model
    if ARGS.grip_force_test:
        tag+='_force_test'
    ids=c['follower_ids']
    fixed=list(robot.body_names).index('gripper')
    payload=scene['payload']; sensors=[scene['grasp_fixed'],scene['grasp_moving']]
    metrology=FingerMetrology(c['simulation'].stage,'/World/envs/env_0/Follower')
    if not ARGS.headless:
        from isaacsim.core.rendering_manager import ViewportManager
        ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(1.4,.4,1.65),target=(0.,1.6,1.1))
    channel.closed=-.1
    q=c['leader_home'].copy(); q[4]=math.pi/2
    rows=[];hold_rotation=[];demo_observations=[];demo_actions=[];demo_phases=[]
    from grip_slip_compensation import SlipCompensator
    slip_guard=SlipCompensator(DT)
    active_phase=[0];origin_frame=c['frame']
    def observe_slip(phase,t):
        pf0=robot.data.body_pos_w.torch[0,fixed].cpu().numpy()
        rf0=rotation(robot.data.body_quat_w.torch[0,fixed].cpu().numpy())
        p0=payload.data.root_pos_w.torch[0].cpu().numpy()
        forces0=[float(s.data.normal_force_matrix_w.torch.reshape(-1,3).sum(0).norm()) for s in sensors]
        proposed=slip_guard.update((p0-pf0)@rf0,rf0,forces0,phase in (3,4),t)
        if ARGS.grip_adaptive and compliant:
            guard.target_force=proposed
    flight.grip_slip_observer=lambda frame:observe_slip(active_phase[0],(frame-origin_frame)*DT)
    def tick(phase):
        if c['status_label'] is not None:
            c['status_label'].text='Physical grasp: '+['Arm setup','Slow approach','Close / contact','Lift 120 mm','Hold payload','Force response test','Release test','Slip limit: return to support'][phase]
        c['set_leader_target'](q)
        active_phase[0]=phase
        masses=robot.data.body_mass.torch[0]
        com=(robot.data.body_com_pos_w.torch[0]*masses[:,None]).sum(0)/masses.sum()
        root=robot.data.root_state_w.torch[0].cpu().numpy().copy()
        body_R=rotation(robot.data.root_quat_w.torch[0].cpu().numpy())
        state=np.r_[root,robot.data.joint_pos.torch[0,ids].cpu().numpy(),
                    robot.data.joint_vel.torch[0,ids].cpu().numpy(),
                    body_R.T@(com.cpu().numpy()-root[:3])]
        demo_observations.append(np.r_[state,payload.data.root_state_w.torch[0].cpu().numpy(),flight.ref.copy()])
        demo_actions.append(np.r_[flight.ref.copy(),0.,q[:5],channel.g])
        demo_phases.append(phase)
        step(sample(q))
        p=payload.data.root_pos_w.torch[0].cpu().numpy().copy()
        pf=robot.data.body_pos_w.torch[0,fixed].cpu().numpy().copy()
        rf=rotation(robot.data.body_quat_w.torch[0,fixed].cpu().numpy())
        forces=np.array([np.linalg.norm(s.data.normal_force_matrix_w.torch.cpu().numpy().reshape(-1,3).sum(0)) for s in sensors])
        friction=np.array([s.data.friction_force_matrix_w.torch.cpu().numpy().reshape(-1,3).sum(0) for s in sensors])
        if phase==4 and not hold_rotation:hold_rotation.append(rf.copy())
        euler=main.q2e(robot.data.root_quat_w.torch)[0].cpu().numpy()
        rows.append(np.r_[len(rows)*DT,phase,p,payload.data.root_lin_vel_w.torch[0].cpu().numpy(),
                          pf,robot.data.root_pos_w.torch[0].cpu().numpy(),
                          float(robot.data.joint_pos.torch[0,ids[5]]),forces,
                          guard.target if compliant else channel.angle(channel.g),
                          np.max(np.abs(robot.data.joint_pos.torch[0,ids[:5]].cpu().numpy()-q[:5])),
                          euler,flight.ref.copy(),flight.telemetry[-1][15:19],flight.last_scale,
                          (p-pf)@rf,np.linalg.norm(friction,axis=1),-friction[:,2].sum(),
                          flight.ref_velocity[2],guard.target_force if compliant else 0.,
                          slip_guard.filtered_speed,slip_guard.downward_displacement])
        tick.row_count=len(rows)
        return p,pf,rf
    channel.g=channel.normalized(.9)
    for _ in range(240): p,pf,rf=tick(0)
    # Measure actual fixed pad at the intended insertion depth.
    hits=metrology.intersections(metrology.geometry['gripper'],.08)
    inner=float(hits.max())
    local=np.array([inner+ARGS.grasp_size/2+.005,0.,-.08])
    log('物理抓取 初始payload=%s 固定指内表面X=%.6f 局部夹持点=%s R=%s'
        %(p.tolist(),inner,local.tolist(),rf.tolist()))
    # Endpoint based on the measured grasp point relative to UAV origin.
    offset=pf+rf@local-robot.data.root_pos_w.torch[0].cpu().numpy()
    initial_object=p.copy()
    destination=p-offset
    start=flight.ref.copy()
    approach=np.array([0.,1.,0.])
    if getattr(ARGS,'follower_asset',None):
        approach=-rf[:,2].copy();approach[2]=0.
        approach/=np.linalg.norm(approach)
    pre=destination-.20*approach
    if getattr(ARGS,'follower_asset',None):
        # The yawed installation reaches sideways during the long transit.
        # Keep it above the object, then descend at the stand-off point.
        high=max(float(start[2]),float(pre[2]))+.15
        for i in range(300):
            u=min(1.,i/240.);u=u*u*(3-2*u)
            flight.ref[:]=start;flight.ref[2]=start[2]+u*(high-start[2])
            p,pf,rf=tick(1)
        high_start=flight.ref.copy();high_pre=pre.copy();high_pre[2]=high
        for i in range(900):
            u=min(1.,i/720.);u=u*u*(3-2*u)
            flight.ref[:]=high_start+u*(high_pre-high_start)
            p,pf,rf=tick(1)
        for i in range(360):
            u=min(1.,i/300.);u=u*u*(3-2*u)
            flight.ref[:]=high_pre+u*(pre-high_pre)
            p,pf,rf=tick(1)
    else:
        for i in range(900):
            u=min(1.,i/720.);u=u*u*(3-2*u)
            flight.ref[:]=start+u*(pre-start)
            p,pf,rf=tick(1)
    if getattr(ARGS,'follower_asset',None):
        if ARGS.grasp_arm_motion:
            from yaw90_arm_motion import run as move_at_standoff
            p,pf,rf=move_at_standoff(q,flight,tick,initial_object,local,approach,output,ARGS.grasp_arm_motion,log,DT,getattr(ARGS,'grasp_causal_motion','off'))
        from yaw90_approach import run as align_and_insert
        p,pf,rf=align_and_insert(flight,tick,initial_object,local,approach,output,log,DT)
    else:
        for i in range(720):
            desired=initial_object-.20*max(0.,1.-i/480.)*approach
            correction=desired-(pf+rf@local)
            flight.ref[:]+=np.clip(correction,-.025,.025)*DT*2.
            p,pf,rf=tick(1)
    log('物理抓取 接近误差mm=%s'%(1000*(pf+rf@local-p)).tolist())
    approach_error=1000*(pf+rf@local-p)
    if compliant:
        guard.enabled=True
        guard.target=float(robot.data.joint_pos.torch[0,ids[5]])
    for i in range(600 if compliant else 240):
        channel.g=channel.normalized(.9)*max(0.,1.-i/180.)
        p,pf,rf=tick(2)
    lift_start=flight.ref.copy()
    initial_z=float(initial_object[2])
    lift_frames=0;pause_frames=0;progress_frame=0;safe_abort=None
    for i in range(900 if ARGS.grip_adaptive else 300):
        pause=ARGS.grip_adaptive and (len(rows)*DT<slip_guard.pause_until or slip_guard.state=='contact_lost')
        progress=min(1.,progress_frame/240.)
        flight.ref_velocity[2]=.12*6*progress*(1-progress)/4. if progress_frame<240 and not pause else 0.
        u=progress*progress*(3-2*progress)
        flight.ref[:]=lift_start+np.array([0.,0.,.12*u])
        p,pf,rf=tick(3)
        lift_frames+=1;pause_frames+=int(pause)
        if (ARGS.grip_adaptive and slip_guard.force>=slip_guard.max_force-.001
                and slip_guard.debounce>=2 and guard.raw.mean()>=.9*slip_guard.max_force):
            safe_abort=dict(reason='persistent slip at force cap',t=len(rows)*DT,
                            force_reference_N=guard.target_force,measured_forces_N=guard.raw.tolist(),
                            slip_mm=slip_guard.downward_displacement*1000)
            break
        if not pause:progress_frame+=1
        if progress_frame>=300:break
    flight.ref_velocity[:]=0.
    if safe_abort is not None:
        return_start=flight.ref.copy()
        for i in range(180):
            progress=min(1.,i/120.);u=progress*progress*(3-2*progress)
            flight.ref[:]=return_start+u*(lift_start-return_start)
            flight.ref_velocity[:]=(lift_start-return_start)*6*progress*(1-progress)/2. if i<120 else 0.
            p,pf,rf=tick(7)
        flight.ref_velocity[:]=0.
        supported=bool(abs(float(p[2])-initial_z)<.002 and np.linalg.norm(p[:2]-initial_object[:2])<.01
                       and abs(float(payload.data.root_lin_vel_w.torch[0,2]))<.005)
        safe_abort.update(returned_to_support=supported,object_position=p.tolist())
        if supported:
            channel.g=1.
            for _ in range(180):p,pf,rf=tick(7)
        log('滑移限力中止 '+str(safe_abort))
    for _ in range(300): p,pf,rf=tick(4)
    if ARGS.grip_force_test and compliant:
        for target_force in (.6,1.2,1.):
            guard.target_force=target_force
            first=len(rows)
            for _ in range(180):p,pf,rf=tick(5)
            response=np.asarray(rows[first:])
            log('力阶跃 target=%.2fN 末1s均值=%s 峰值=%s 载荷z范围=%s'
                %(target_force,response[-60:,15:17].mean(0).tolist(),response[:,15:17].max(0).tolist(),
                  [float(response[:,4].min()),float(response[:,4].max())]))
        release_z=float(p[2])
        channel.g=1.
        for _ in range(180):p,pf,rf=tick(6)
        log('主动释放：载荷下降=%.4fm 末端接触力=%sN 实际夹爪角=%.4frad'
            %(release_z-p[2],rows[-1][15:17].tolist(),rows[-1][14]))
    a=np.asarray(rows)
    np.savez(output/'demonstration.npz',observation=np.asarray(demo_observations,dtype='float32'),
             action=np.asarray(demo_actions,dtype='float32'),phase=np.asarray(demo_phases),
             action_names=np.array(['ref_x','ref_y','ref_z','yaw_reference','pan','lift','elbow','wrist_flex','wrist_roll','grip_g']),
             observation_semantics='robot28 + payload_root13 (simulation oracle) + current_reference3; before physics step',dt=DT)
    np.savez(output/('data.npz' if ARGS.grasp_output else tag+'_data.npz'),data=a,
             columns=np.array(['t','phase','obj_x','obj_y','obj_z','obj_vx','obj_vy','obj_vz',
                               'finger_x','finger_y','finger_z','uav_x','uav_y','uav_z','q_grip',
                               'normal_fixed','normal_moving','q_target','arm_error_rad',
                               'roll','pitch','yaw','ref_x','ref_y','ref_z',
                               'u0','u1','u2','u3','allocation_scale',
                               'obj_rel_x','obj_rel_y','obj_rel_z','friction_fixed','friction_moving','friction_support_world_z',
                               'ref_vz','force_reference_N','slip_filtered_down_speed_m_s','slip_down_displacement_m']))
    hold=a[a[:,1]==4]
    contact_fraction=float(np.all(hold[:,15:17]>.01,axis=1).mean())
    lift=float(hold[:,4].min()-initial_z)
    drop=float(hold[0,4]-hold[-1,4])
    relative_delta=(hold[:,30:33]-hold[0,30:33])@hold_rotation[0].T
    slip=float(np.max(np.maximum(-relative_delta[:,2],0.)))
    lift_phase=a[np.isin(a[:,1],[3,4])]
    tilt=np.linalg.norm(lift_phase[:,19:21],axis=1)*180/math.pi
    height_error=abs(lift_phase[:,13]-lift_phase[:,24])
    saturation=float(np.any((lift_phase[:,25:29]<.15)|(lift_phase[:,25:29]>9.),axis=1).mean())
    peak=float(a[:,15:17].max())
    finite=bool(np.isfinite(a).all())
    passed=finite and lift>.08 and slip<.005 and contact_fraction>.95 and peak<=4.
    hover_pass=bool(tilt.max()<=1.2 and height_error.max()<=.005 and saturation<.01)
    hold_height_error=abs(hold[:,13]-hold[:,24])
    hold_tilt=np.linalg.norm(hold[:,19:21],axis=1)*180/math.pi
    safe_abort_pass=bool(safe_abort is not None and safe_abort['returned_to_support'] and
                        np.abs(hold[:,4]-initial_z).max()<.002 and np.linalg.norm(hold[:,5:8],axis=1).max()<.005
                        and peak<=4. and finite)
    summary=dict(grasp_pass=bool(passed),hover_pass=hover_pass,combined_pass=bool(passed and hover_pass),
        arm_motion_family=ARGS.grasp_arm_motion,
        tool_tracking_mode=ARGS.tool_tracking,
        causal_motion_mode=getattr(ARGS,'grasp_causal_motion','off'),
        hover_controller=ARGS.hover_controller,
        slip_compensation=bool(ARGS.grip_adaptive),slip_sensor='PhysX relative object/tool pose (simulation state feedback)',
        slip_first_detection=slip_guard.first_detection,slip_state_end=slip_guard.state,
        lift_hold_slip_max_mm=float(lift_phase[:,39].max()*1000),
        force_reference_max_N=float(a[:,37].max()),force_reference_cap_N=2.5 if ARGS.grip_adaptive else 1.,
        grip_torque_limit_Nm=.18 if ARGS.grip_adaptive else .12,
        grip_deflection_limit_rad=.09 if ARGS.grip_adaptive else .04,
        lift_duration_s=lift_frames*DT,slip_pause_duration_s=pause_frames*DT,
        full_lift_reference_completed=bool(progress_frame>=300),
        safe_abort=safe_abort,
        safe_abort_pass=safe_abort_pass,
        mass_kg=ARGS.grasp_mass,size_m=ARGS.grasp_size,payload_friction=ARGS.grasp_friction,
        pair_friction_controlled=ARGS.grasp_pair_friction,target_force_per_jaw_N=guard.target_force if compliant else None,
        seed=ARGS.grasp_seed,jitter_m=ARGS.grasp_jitter,initial_object=initial_object.tolist(),
        thrust_model=ARGS.thrust_model,lift_min_mm=lift*1000,relative_downward_slip_max_mm=slip*1000,
        follower_asset=main.FOLLOWER_ASSET,approach_direction_world=approach.tolist(),
        transit_clearance_m=.15 if getattr(ARGS,'follower_asset',None) else 0.,
        world_drop_end_mm=drop*1000,bilateral_contact_pct=contact_fraction*100,
        peak_contact_force_N=peak,hold_mean_forces_N=hold[:,15:17].mean(0).tolist(),
        hold_arm_error_rad=float(hold[:,18].max()),lift_hold_tilt_max_deg=float(tilt.max()),
        lift_hold_height_error_max_mm=float(height_error.max()*1000),saturation_pct=saturation*100,
        hold_height_error_max_mm=float(hold_height_error.max()*1000),hold_tilt_max_deg=float(hold_tilt.max()),
        hold_hover_pass=bool(hold_height_error.max()<=.005 and hold_tilt.max()<=1.2),
        hold_friction_support_N=float(hold[:,35].mean()),finite=finite,
        approach_error_mm=approach_error.tolist(),
        criteria=dict(lift_mm_min=80,relative_slip_mm_max=5,contact_pct_min=95,force_peak_N_max=4,
                      tilt_deg_max=1.2,height_error_mm_max=5,saturation_pct_max=1),
        material_report=c.get('material_report'),size_known_to_planner=True)
    import json
    (output/('summary.json' if ARGS.grasp_output else tag+'_summary.json')).write_text(json.dumps(summary,indent=2),encoding='utf-8')
    log('物理抓取 %s: 保持5s最小抬升=%.4fm 下滑=%.4fm 双侧接触比例=%.3f 力峰值=%sN'
        %('PASS' if passed else 'FAIL',lift,drop,contact_fraction,a[:,15:17].max(0).tolist()))
    log('夹持控制=%s 保持段平均力=%sN 保持段峰值=%sN 五臂误差峰值=%.6frad 数据=%s'
        %(ARGS.grasp_control,hold[:,15:17].mean(0).tolist(),hold[:,15:17].max(0).tolist(),
          hold[:,18].max(),tag+'_data.npz'))
    log('鲁棒性验收 '+json.dumps(summary,ensure_ascii=False))
    if c['status_label'] is not None:
        c['status_label'].text='Physical grasp %s | lift %.1f mm | bilateral contact %.1f%% | hold 5 s'%('PASS' if passed else 'FAIL',lift*1000,contact_fraction*100)
    if not ARGS.headless:
        if ARGS.grasp_output:
            import omni.ui as ui
            panel=ui.Window('Grasp %s | %.0fg / mu %.2f'%(ARGS.hover_controller,ARGS.grasp_mass*1000,ARGS.grasp_friction),width=530,height=280)
            with panel.frame:
                with ui.VStack(spacing=8):
                    ui.Label('Grasp %s | minimum lift %.1f mm'%('PASS' if passed else 'FAIL',lift*1000))
                    ui.Label('Bilateral contact %.1f%% | max relative hold slip %.3f mm'%(contact_fraction*100,slip*1000))
                    ui.Label('Peak contact %.3f N | hold z error %.2f mm'%(peak,hold_height_error.max()*1000))
                    ui.Label('Lift tracking %s: %.2f mm (5 mm limit)'%('PASS' if hover_pass else 'FAIL',height_error.max()*1000))
                    ui.Label('Hover %s | baseline010 | %s'%(ARGS.hover_controller,'slip feedback, 2.5 N cap' if ARGS.grip_adaptive else 'fixed 1 N per jaw'),word_wrap=True)
                    if ARGS.grasp_arm_motion and ARGS.tool_tracking!='legacy':
                        from measure_tool_tracking import measure
                        motion_metrics=measure(output)
                        ui.Label('Tool motion RMS %.2f mm | peak %.2f mm'%(motion_metrics['tool_rms_mm'],motion_metrics['tool_peak_mm']))
                        ui.Label('Tracking mode: '+ARGS.tool_tracking)
                    if safe_abort is not None:
                        ui.Label('Force cap: lift aborted | returned to support: %s'%safe_abort['returned_to_support'])
            flight.grasp_acceptance_window=panel
        from isaacsim.core.rendering_manager import ViewportManager
        ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(.85,1.05,1.65),target=(0.,2.,1.15))
        from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
        import tempfile,shutil
        capture_path=Path(tempfile.gettempdir())/'robust_grasp_view.png'
        for _ in range(3):tick(4)
        capture_viewport_to_file(get_active_viewport(),str(capture_path))
        for _ in range(30): tick(4)
        if capture_path.exists():shutil.copy2(capture_path,output/('view.png' if ARGS.grasp_output else tag+'.png'))
    return q
