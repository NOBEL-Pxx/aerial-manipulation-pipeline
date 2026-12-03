"""EGO references -> frozen flight controller, with independent PhysX scoring.

world = meters, Z up; quaternions xyzw; physics dt exactly 1/60.
The planner's acceleration/yaw are recorded, not silently injected into a
controller without those interfaces. Position and velocity use existing ports.
"""
import json,os,socket,time
from pathlib import Path
import numpy as np
ACTIVE_PANEL=None

def run(ctx):
    global ACTIVE_PANEL
    import torch
    import omni.ui as ui
    from isaacsim.core.rendering_manager import ViewportManager
    from collision_probe import ContactProbe
    args=ctx['ARGS'];app=ctx['APP'];flight=ctx['flight'];robot=ctx['follower']
    sim=ctx['simulation'];scene=ctx['scene'];DT=1/60
    assert ctx['DT']==DT
    out=Path(args.inspection);mission=os.environ.get('EGO_MISSION','roundtrip')
    scripted=os.environ.get('EGO_SCRIPTED_HANDOFF')=='1'
    keyboard_checkpoint=os.environ.get('EGO_KEYBOARD_CHECKPOINT')=='1'
    mode=ctx['mode_state'];manual=ctx['manual_flight'];probe=ContactProbe(scene,('body_contact','arm_contact'),out)
    def arr(x):return x.torch[0].cpu().numpy().copy()
    def position():return arr(robot.data.root_pos_w)
    def velocity():return arr(robot.data.root_lin_vel_w)
    campus=mission=='campus';inspection=mission!='roundtrip'
    site=json.loads(Path(os.environ['EGO_SITE_JSON']).read_text()) if campus else None
    home=position();destination=np.array(site['goal']) if campus else home+np.array([0.,8.,0.])
    nav_origin=np.r_[home[:2],0.] if campus else np.zeros(3)
    obstacle_center=np.array(site['obstacle']) if campus else np.array([0.,4.,2.])
    goals=[destination,home.copy()]
    runtime=dict(manual=False,resume=False,requested=False,complete=False)
    events=[];rows=[];epoch=0;seq=0;leg=0;dwell=0;done=False;fault=None
    last_cmd=None;hold_anchor=home.copy();last_reply=None;start=time.perf_counter();start_frame=ctx['frame']
    cloud=[];cloud_frames=0;memory={};shot=False;handoffs=0;keyboard_samples=[]
    perception_ready=not inspection
    def event(name,**kw):
        e=dict(event=name,seq=seq,t=seq*DT,**kw);events.append(e);ctx['log']('EGO '+json.dumps(e))
    def takeover():runtime['requested']=True
    def resume():runtime['resume']=True
    if not args.headless:
        ctx['inspection_window'].visible=False
        panel=ui.Window('EGO | Isaac physical pipeline',width=430,height=370)
        ACTIVE_PANEL=panel
        panel.position_x=50;panel.position_y=100
        with panel.frame:
            with ui.VStack(spacing=6):
                ui.Label('Run: '+out.name,height=26)
                ui.Label('EGO planner -> frozen aircraft controller',height=26)
                ui.Label('Actual PhysX feedback | no ideal simulator',height=24)
                label=ui.Label('Starting ROS bridge...',height=90,word_wrap=True)
                hold_button=ui.Button('Take over / Hold',clicked_fn=takeover,height=35)
                resume_button=ui.Button('Run / Resume EGO inspection',clicked_fn=resume,height=35)
                ui.Label('Arrows: move | Ctrl+Up/Down: altitude\nF8: take over | Enter: resume',height=46)
    else:label=None
    mode.update(mode='inspection',abort=False)
    manual.select_profile('campus',home)
    # This low-altitude fixture keeps the full hanging arm above the floor.
    manual.z_min=1.1;manual.z_max=3.0
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.settimeout(.025)
    endpoint=(os.environ['EGO_HOST'],11541)
    horizon_s=180 if inspection else 120
    (out/'protocol.json').write_text(json.dumps(dict(schema='ego_isaac_v1',mission=mission,
        horizon_s=horizon_s,goals=[p.tolist() for p in goals],controller='frozen AST verified',
        dt=DT,odom='PhysX only',command_timeout_sim_s=.25,position_lead_limit_m=1.,
        manual_altitude_band_m=[1.1,3.0],abort_altitude_band_m=[1.0,3.5],
        success_goal_error_m=.15,success_speed_m_s=.08,goal_dwell_s=1.,
        rgbd=inspection,scripted_handoff=scripted,keyboard_checkpoint=keyboard_checkpoint,controller_yaw='locked baseline',
        nav_origin_world=nav_origin.tolist(),site=site,obstacle_center_world=obstacle_center.tolist(),
        stage='campus short-range inspection' if campus else ('controlled RGB-D inspection fixture' if inspection else 'open-field roundtrip')),indent=2))
    if inspection:
        from pxr import UsdGeom,UsdPhysics,Gf
        # Ground-truth fixtures exist only in PhysX. No boxes are sent to EGO.
        def box(path,center,size,color):
            cube=UsdGeom.Cube.Define(sim.stage,path);cube.CreateSizeAttr(1.)
            cube.AddTranslateOp().Set(Gf.Vec3d(*center));cube.AddScaleOp().Set(Gf.Vec3d(*size))
            cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        box('/World/EgoUnmappedObstacle',obstacle_center,(1.2,1.2,4.),(.9,.2,.1))
        if not campus:
            box('/World/EgoInspectionFacade',(0.,10.,2.5),(6.,.2,5.),(.2,.5,.8))
            for i,(xx,zz,color) in enumerate([(-.22,1.28,(1.,.12,.03)),(.22,1.28,(1.,1.,1.)),
                                             (-.22,1.72,(.03,.03,.03)),(.22,1.72,(1.,.12,.03))]):
                box('/World/EgoInspectionMarker%d'%i,(xx,9.87,zz),(.4,.025,.4),color)
        sensor=scene['inspection_camera']
    flight.velocity_limit=.5
    from contact_envelope_diagnostics import ContactEnvelopeDiagnostics
    diagnostics=ContactEnvelopeDiagnostics(sim.stage,robot,out)
    native_contact_frames=set()
    tick_count=0
    def tick():
        nonlocal tick_count
        physical_frame=start_frame+tick_count+1
        diagnostics.frame=physical_frame
        ctx['publish_leader'](arr(ctx['leader'].data.joint_pos)[ctx['leader_ids']])
        ctx['physics_step'](ctx['sim_source'].read())
        probe.poll(frame=physical_frame,pos=position())
        for e in diagnostics.pending:
            if any(np.linalg.norm(c['impulse'])>1e-8 for c in e['contacts']):native_contact_frames.add(physical_frame)
        diagnostics.after_step(physical_frame)
        tick_count+=1
    # Advance ROS sim time only from actual fixed PhysX steps. UDP responds to
    # each state and carries the latest command, not a prerecorded trajectory.
    try:
        seq=0;active_steps=0
        while active_steps<horizon_s*60:
            if not app.is_running():fault='window_closed';break
            p=position();v=velocity();t=1000.+seq*DT
            if runtime['requested'] or (mode.get('abort') and not runtime['manual']):
                runtime.update(manual=True,requested=False,resume=False)
                mode.update(mode='inspection_manual',abort=False,resume_inspection=False)
                ctx['manual_stop']();flight.ref_velocity[:]=0.;hold_anchor=p.copy()
                event('takeover',position=p.tolist());handoffs+=1
            if runtime['manual'] and (runtime['resume'] or mode.get('resume_inspection')):
                runtime.update(manual=False,resume=False)
                mode.update(mode='inspection',abort=False,resume_inspection=False)
                epoch+=1;last_cmd=None;hold_anchor=p.copy();flight.ref[:]=p;flight.ref_velocity[:]=0.
                event('resume_replan_from_actual',position=p.tolist(),goal=goals[leg].tolist())
            if scripted and inspection and handoffs==0 and np.linalg.norm(p[:2]-home[:2])>1.5:
                takeover();script_start=seq
            if scripted and runtime['manual']:
                manual.on_key('LEFT_CONTROL',True);manual.on_key('UP',seq-script_start<60)
                if seq-script_start>=60:manual.on_key('LEFT_CONTROL',False);resume()
            if inspection and seq%12==0:
                # A level gimballed front RGB-D sensor; its commanded/capture pose
                # is logged. This is not a fixed-body camera verification.
                heading=goals[leg][:2]-p[:2];heading/=max(np.linalg.norm(heading),1e-9)
                eye=p+np.r_[heading*.65,.18]
                x=lambda a:torch.tensor([a.tolist()],dtype=torch.float32)
                sensor.set_world_poses_from_view(x(eye),x(eye+np.r_[heading,0.]))
                for _ in range(3):
                    sim.render();sensor.update(DT,force_recompute=True)
                    _=sensor.data.output['distance_to_image_plane']
                depth=arr(sensor.data.output['distance_to_image_plane']).squeeze()
                K=arr(sensor.data.intrinsic_matrices)
                info=sensor.data.info or {}
                capture=info.get('capture') or (info.get('distance_to_image_plane') or {}).get('capture')
                capture_used=False
                if capture:
                    from scipy.spatial.transform import Rotation
                    def host(v):
                        v=getattr(v,'torch',v)
                        return v.cpu().numpy() if hasattr(v,'cpu') else np.asarray(v)
                    eye=host(capture['pos_w']).reshape(-1,3)[0]
                    quat=host(capture['quat_w_world']).reshape(-1,4)[0]
                    heading=Rotation.from_quat(quat).apply([1.,0.,0.])[:2]
                    heading/=np.linalg.norm(heading)
                    K=host(capture['intrinsic_matrices']).reshape(-1,3,3)[0]
                    capture_used=True
                from campus_inspection import point_cloud
                points=point_cloud(depth,K,eye,heading)
                valid_depth=int((np.isfinite(depth)&(depth>.7)&(depth<35.)).sum())
                if valid_depth>50 and not perception_ready:
                    perception_ready=True;event('rgbd_ready',valid_pixels=valid_depth,capture_metadata=capture_used)
                if len(points) and not (out/'initial_rgbd.npz').exists():
                    np.savez(out/'initial_rgbd.npz',depth=depth,K=K,eye=eye,heading=heading,points=points,
                             rgb=arr(sensor.data.output['rgb']))
                for point in points[::2]:
                    if .15<point[2]<7.5:memory[tuple(np.round(point/.12).astype(int))]=point.tolist()
                cloud=[(np.asarray(val)-nav_origin).tolist() for val in memory.values() if np.linalg.norm(np.asarray(val)-p)<7.]
                if len(cloud)>600:cloud=cloud[::int(np.ceil(len(cloud)/600))]
                cloud_frames+=1
                with (out/'sensor_frames.jsonl').open('a') as f:
                    f.write(json.dumps(dict(seq=seq,eye=eye.tolist(),heading=heading.tolist(),
                        points=len(points),published=len(cloud),valid_depth_pixels=valid_depth,
                        capture_metadata_used=capture_used))+'\n')
            d=dict(seq=seq,t=t,p=(p-nav_origin).tolist(),v=v.tolist(),q_xyzw=arr(robot.data.root_quat_w).tolist(),
                goal_epoch=epoch,goal=(goals[leg]-nav_origin).tolist(),planning_enabled=perception_ready and not runtime['manual'])
            if seq%6==0:d['cloud']=cloud if inspection else []
            sock.sendto(json.dumps(d).encode(),endpoint)
            try:
                raw,_=sock.recvfrom(65500);reply=json.loads(raw);last_reply=reply
                candidate=reply.get('command')
                if candidate and candidate['epoch']==epoch and -.05<=t-candidate['t']<=.25:
                    vals=np.r_[candidate['p'],candidate['v'],candidate['a']]
                    if np.isfinite(vals).all():
                        candidate['p_nav']=candidate['p'];candidate['p']=(np.array(candidate['p'])+nav_origin).tolist()
                        last_cmd=candidate
            except socket.timeout:pass
            fresh=last_cmd is not None and -.05<=t-last_cmd['t']<=.25
            if last_cmd is not None and not fresh and not runtime['manual'] and not done:
                # Never jump back to the original takeoff anchor after an
                # in-flight command loss. Capture the measured pose once and
                # require explicit resume, which requests a new odometry plan.
                runtime.update(manual=True,resume=False,requested=False)
                mode.update(mode='inspection_manual',abort=False,resume_inspection=False)
                ctx['manual_stop']();hold_anchor=p.copy();flight.ref_velocity[:]=0.
                event('command_timeout_hold',position=p.tolist(),command_age_s=t-last_cmd['t'])
                last_cmd=None;handoffs+=1
            if runtime['manual']:
                flight.ref[:]=manual.update(DT,p);flight.ref_velocity[:]=manual.last_velocity
                if not args.headless and not scripted:
                    import carb.input
                    api=ctx['input_interface'];keyboard=ctx['keyboard']
                    pressed={k:bool(api.get_keyboard_value(keyboard,getattr(carb.input.KeyboardInput,k))>0)
                             for k in ('UP','DOWN','LEFT','RIGHT','LEFT_CONTROL','RIGHT_CONTROL')}
                    if any(pressed.values()):
                        keyboard_samples.append(dict(seq=seq,keys=pressed,p=p.tolist(),ref_v=flight.ref_velocity.tolist()))
            elif fresh and not done:
                cmdp=np.array(last_cmd['p']);lead=float(np.linalg.norm(cmdp-p))
                if lead>1.:
                    fault='reference_lead_exceeded';hold_anchor=p.copy();done=True
                    event(fault,lead_m=lead)
                else:
                    flight.ref[:]=cmdp;flight.ref_velocity[:]=last_cmd['v']
            else:
                flight.ref[:]=hold_anchor;flight.ref_velocity[:]=0.
            tick();after=position();err=float(np.linalg.norm(after-goals[leg]))
            rows.append(dict(seq=seq,t=seq*DT,leg=leg,manual=runtime['manual'],p=after.tolist(),v=velocity().tolist(),
                ref=flight.ref.tolist(),ref_v=flight.ref_velocity.tolist(),command=last_cmd,
                fresh=fresh,scale=flight.last_scale,contact_frames=probe.contact_frames,
                quaternion_xyzw=arr(robot.data.root_quat_w).tolist()))
            if seq%60==0:
                (out/'progress.json').write_text(json.dumps(dict(seq=seq,leg=leg,p=after.tolist(),
                    error_m=err,manual=runtime['manual'],plans=last_reply.get('plans',0) if last_reply else 0,
                    contact_frames=probe.contact_frames,fresh=fresh,cloud_frames=cloud_frames)))
            if (probe.contact_frames or native_contact_frames) and not fault:
                fault='physical_contact';done=True;hold_anchor=after.copy();event(fault)
            if not (1.0<after[2]<3.5) or np.linalg.norm(after[:2]-home[:2])>14:
                fault='flight_envelope_exceeded';done=True;hold_anchor=after.copy()
            if not runtime['manual'] and fresh and not done:
                dwell=dwell+1 if err<.15 and np.linalg.norm(velocity())<.08 else 0
                if dwell>=60:
                    event('goal_reached',leg=leg,error_m=err)
                    if leg==0:
                        if inspection:
                            from PIL import Image
                            # The arrival direction may reverse while settling.
                            # Aim explicitly at the facade for the inspection shot.
                            target=np.array(site['facade']) if campus else np.array([0.,10.,after[2]+.18])
                            forward=target[:2]-after[:2];forward/=np.linalg.norm(forward)
                            eye=after+np.r_[forward*.65,.18]
                            x=lambda a:torch.tensor([a.tolist()],dtype=torch.float32)
                            sensor.set_world_poses_from_view(x(eye),x(target))
                            for _ in range(3):
                                sim.render();sensor.update(DT,force_recompute=True)
                                _=sensor.data.output['rgb']
                            rgb=arr(sensor.data.output['rgb'])
                            Image.fromarray(rgb[...,:3].astype('uint8')).save(out/'inspection_rgb.png');shot=True
                            event('inspection_photo',eye=eye.tolist(),target=target.tolist())
                        leg=1;epoch+=1;last_cmd=None;hold_anchor=after.copy();dwell=0
                        if keyboard_checkpoint:
                            takeover();event('physical_keyboard_checkpoint')
                    else:done=True;runtime['complete']=True;hold_anchor=home.copy();event('roundtrip_complete')
            if not args.headless and seq%15==0:
                direction=goals[leg][:2]-after[:2];direction/=max(np.linalg.norm(direction),1e-9)
                right=np.array([direction[1],-direction[0]])
                eye=after+np.r_[-direction*4+right*3,2.5]
                ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=eye.tolist(),target=after.tolist())
                label.text=('EGO | %s | leg %d/2\nGoal error %.3f m | contact frames %d\nPlans %s | fresh %s\n%s' %
                    ('MANUAL' if runtime['manual'] else 'AUTO',leg+1,err,probe.contact_frames,
                     last_reply.get('plans',0) if last_reply else 0,fresh,fault or ('WAITING FOR PHYSICAL KEYS' if runtime['manual'] else 'Physics running')))
            if done:
                # Retain five seconds of post-task physical monitoring.
                for k in range(300):
                    flight.ref[:]=hold_anchor;flight.ref_velocity[:]=0.;tick()
                break
            if not runtime['manual']:active_steps+=1
            seq+=1
        if not done:fault='task_timeout'
    finally:
        sock.close();probe.write();diagnostics.finish()
        (out/'trace.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        (out/'events.json').write_text(json.dumps(events,indent=2))
        (out/'keyboard_samples.json').write_text(json.dumps(keyboard_samples))
        tracking=[np.linalg.norm(np.asarray(r['p'])-r['ref']) for r in rows if r['fresh'] and not r['manual']]
        result=dict(completed=runtime['complete'],passed=bool(runtime['complete'] and not fault and probe.contact_frames==0 and not native_contact_frames),
            fault=fault,contact_frames=probe.contact_frames,steps=len(rows),
            native_impulse_contact_frames=len(native_contact_frames),
            tracking_rms_m=float(np.sqrt(np.mean(np.square(tracking)))) if tracking else None,
            tracking_max_m=float(max(tracking)) if tracking else None,final_error_m=float(np.linalg.norm(position()-home)),
            plans=last_reply.get('plans',0) if last_reply else 0,cloud_frames=cloud_frames,photo_saved=shot,
            handoffs=handoffs,scripted_handoff=scripted,
            physical_keyboard_acceptance=bool(not scripted and any(r['ref_v'][2]>.05 for r in keyboard_samples)
                and any(r['ref_v'][2]<-.05 for r in keyboard_samples) and runtime['complete']),
            controller_ast_identical=True,stage=mission)
        (out/'result.json').write_text(json.dumps(result,indent=2));ctx['log']('EGO RESULT '+str(result))
        flight.ref[:]=position();flight.ref_velocity[:]=0.;mode.update(mode='teleop',abort=False)
        if label:
            label.text=('%s | %s\nContacts %d | native impulse frames %d\nTracking RMS %.1f mm | return error %.1f mm\nPhoto %s | physical keyboard %s' %
                ('PASS' if result['passed'] else 'FAILED',mission,probe.contact_frames,len(native_contact_frames),
                 (result['tracking_rms_m'] or 0.)*1000,result['final_error_m']*1000,shot,result['physical_keyboard_acceptance']))
            hold_button.enabled=False;resume_button.enabled=False
            direction=destination[:2]-home[:2];direction/=max(np.linalg.norm(direction),1e-9)
            ViewportManager.set_camera_view('/OmniverseKit_Persp',
                eye=(home+np.r_[-direction*9+np.array([5.,0.]),6.]).tolist(),
                target=(home+np.r_[direction*3,0.]).tolist())
