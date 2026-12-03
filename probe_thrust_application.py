"""Audit actual wrench buffers and paired physics impulses, no asset edits."""
import ast,copy,json,hashlib
from pathlib import Path
import numpy as np
import torch
from thrust_models import get_model,NAMES

def run(c):
    import __main__ as main
    from pxr import Usd,UsdGeom,UsdPhysics
    OUT=Path(main.__file__).parent/'results/thrust_application';OUT.mkdir(exist_ok=True)
    robot,flight,sink=c['follower'],c['flight'],c['sink']
    step=c['physics_step'];sample=c['source_sample'];target=c['leader_home'].copy()
    main.log('推力审计开始：不改资产方位；baseline010与candidate013同通道灵敏度对比')
    stage=c['simulation'].stage;root=stage.GetPrimAtPath('/World/envs/env_0/Follower')
    bodies={p.GetName():p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
    structure={}
    for name in ('base_link',*NAMES):
        p=bodies[name]
        visual=stage.GetPrimAtPath(str(p.GetPath())+'/visuals')
        meshes=[]
        if visual:
            meshes=[str(x.GetPath()) for x in Usd.PrimRange(visual,Usd.TraverseInstanceProxies()) if x.IsA(UsdGeom.Mesh)]
        gprims=[]
        for x in Usd.PrimRange(p,Usd.TraverseInstanceProxies()):
            if not x.IsA(UsdGeom.Gprim):continue
            owner=x
            while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):owner=owner.GetParent()
            if owner.GetPath()!=p.GetPath():continue
            gprims.append(dict(path=str(x.GetPath()),type=x.GetTypeName(),
                visibility=str(UsdGeom.Imageable(x).ComputeVisibility()),
                collision=x.HasAPI(UsdPhysics.CollisionAPI)))
        joints=[]
        for j in Usd.PrimRange(root):
            if j.IsA(UsdPhysics.Joint):
                joint=UsdPhysics.Joint(j)
                if p.GetPath() in [*joint.GetBody0Rel().GetTargets(),*joint.GetBody1Rel().GetTargets()]:
                    p0=joint.GetLocalPos0Attr().Get();p1=joint.GetLocalPos1Attr().Get()
                    joints.append(dict(path=str(j.GetPath()),type=j.GetTypeName(),
                        body0=[str(t) for t in joint.GetBody0Rel().GetTargets()],
                        body1=[str(t) for t in joint.GetBody1Rel().GetTargets()],
                        pos0=list(p0) if p0 is not None else None,pos1=list(p1) if p1 is not None else None))
        structure[name]=dict(path=str(p.GetPath()),visual_mesh_count=len(meshes),meshes=meshes,
                             owned_geometric_prims=gprims,joints=joints)
    body_names=list(robot.body_names);R=main.rotation_matrix(robot.data.root_quat_w.torch)[0]
    rootp=robot.data.root_pos_w.torch[0]
    structure['physical_body_pos_root']=((robot.data.body_pos_w.torch[0]-rootp)@R).cpu().numpy().tolist()
    structure['physical_body_com_root']=((robot.data.body_com_pos_w.torch[0]-rootp)@R).cpu().numpy().tolist()
    structure['body_names']=body_names
    sdk=Path(r'D:\Software\Miniconda3\envs\vla\Lib\site-packages\isaaclab_assets\robots\arl_robot_1.py')
    tree=ast.parse(sdk.read_text(encoding='utf-8'))
    cfg=next(n.value for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='ARL_ROBOT_1_CFG' for t in n.targets))
    official={k.arg:ast.literal_eval(k.value) for k in cfg.keywords if k.arg in ('rotor_directions','allocation_matrix')}
    original=flight.apply
    control={};last={}
    def wrapped():
        result=original()
        composer=robot.permanent_wrench_composer
        f0=composer.out_force_b.torch.cpu().numpy().copy()
        t0=composer.out_torque_b.torch.cpu().numpy().copy()
        delta=control.get('delta',np.zeros(4))
        dw=flight.allocation.numpy()@delta
        composer.add_forces_and_torques_index(
            forces=torch.tensor([[[0.,0.,float(dw[0])]]],dtype=torch.float32),
            torques=torch.tensor(dw[1:].reshape(1,1,3),dtype=torch.float32),
            body_ids=(0,),env_ids=flight.env0,is_global=False)
        last.update(force=composer.out_force_b.torch.cpu().numpy().copy(),
                    torque=composer.out_torque_b.torch.cpu().numpy().copy(),
                    delta_force=composer.out_force_b.torch.cpu().numpy().copy()-f0,
                    delta_torque=composer.out_torque_b.torch.cpu().numpy().copy()-t0,
                    expected_delta_wrench=dw.copy())
        return result
    flight.apply=wrapped
    def snapshot():
        s={k:copy.deepcopy(v) for k,v in flight.__dict__.items() if k not in ('robot','apply','telemetry')}
        return (robot.data.root_state_w.torch.clone(),robot.data.joint_pos.torch.clone(),
                robot.data.joint_vel.torch.clone(),s,sink.last_target.copy())
    def restore(s,model):
        robot.write_root_state_to_sim(s[0].clone());robot.write_joint_state_to_sim(s[1].clone(),s[2].clone())
        for k,v in s[3].items():flight.__dict__[k]=copy.deepcopy(v)
        sink.last_target=s[4].copy();c['scene'].update(0.)
        flight.thrust_model=get_model(model)
        flight.allocation=torch.tensor(flight.thrust_model['allocation'],dtype=torch.float32)
        flight.allocation_pinv=torch.linalg.pinv(flight.allocation[1:])
    base=snapshot();records=[]
    trials=[('motor_'+str(i),np.eye(4)[i]*.1) for i in range(4)]
    trials += [('pure_roll',np.array([.1,-.1,.1,-.1])),('pure_pitch',np.array([.1,.1,-.1,-.1]))]
    try:
        for model in ('baseline010','candidate013_same_channels'):
            restore(base,model);control['delta']=np.zeros(4);step(sample(target))
            null=robot.data.root_state_w.torch[0].cpu().numpy().copy()
            for name,dose in trials:
                restore(base,model);control['delta']=dose;step(sample(target))
                actual=robot.data.root_state_w.torch[0].cpu().numpy().copy()
                row=dict(model=model,trial=name,dose_N=dose.tolist(),
                    root_state_delta_vs_null=(actual-null).tolist(),
                    applied_delta_force_per_body=last['delta_force'][0].tolist(),
                    applied_delta_torque_per_body=last['delta_torque'][0].tolist(),
                    expected_delta_wrench=last['expected_delta_wrench'].tolist(),
                    nonbase_force_max=float(np.max(abs(last['force'][0,1:]))),
                    nonbase_torque_max=float(np.max(abs(last['torque'][0,1:]))))
                records.append(row)
                main.log('推力脉冲 '+json.dumps(row,ensure_ascii=False))
    finally:
        control['delta']=np.zeros(4);restore(base,main.ARGS.thrust_model);flight.apply=original
    report=dict(structure=structure,official=official,official_file=str(sdk),
        official_sha256=hashlib.sha256(sdk.read_bytes()).hexdigest(),records=records,
        default_model=main.ARGS.thrust_model,asset_changed=False,
        actual_application='base_link COM, positions=None; only body index0 receives commanded wrench')
    (OUT/'audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    if not main.ARGS.headless:
        install_overlay(c,OUT,report)


def install_overlay(c,out,report):
    import __main__ as main
    from pxr import UsdGeom,Gf
    from isaacsim.core.rendering_manager import ViewportManager
    import omni.ui as ui
    import tempfile,shutil
    r=c['follower'];rootp=r.data.root_pos_w.torch[0].cpu().numpy()
    overlay=report['structure']['base_link']['path']+'/ThrustAudit'
    for model,color in [('baseline010',(.1,.8,1.)),('candidate013_same_channels',(1.,.5,.05))]:
        modeldata=get_model(model)
        for i,p in enumerate(modeldata['points_body_m']):
            marker=UsdGeom.Sphere.Define(c['simulation'].stage,overlay+'/'+model+'/p%d'%i)
            marker.CreateRadiusAttr(.006);marker.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            UsdGeom.XformCommonAPI(marker).SetTranslate(Gf.Vec3d(*p))
    geometry=Path(main.__file__).parent/'results/azimuth/prop_levels_centers.json'
    if geometry.exists():
        for i,p in enumerate(json.loads(geometry.read_text())['props']):
            marker=UsdGeom.Sphere.Define(c['simulation'].stage,overlay+'/measured_hubs/p%d'%i)
            marker.CreateRadiusAttr(.005);marker.CreateDisplayColorAttr([Gf.Vec3f(.2,1.,.15)])
            v=np.array([p['x'],p['y'],p['z']])
            UsdGeom.XformCommonAPI(marker).SetTranslate(Gf.Vec3d(*v))
    shaft=UsdGeom.Cylinder.Define(c['simulation'].stage,overlay+'/NetForceArrow')
    shaft.CreateRadiusAttr(.002);shaft.CreateHeightAttr(.16);shaft.CreateAxisAttr('Z')
    shaft.CreateDisplayColorAttr([Gf.Vec3f(1.,.05,.8)])
    UsdGeom.XformCommonAPI(shaft).SetTranslate(Gf.Vec3d(0.,0.,.08))
    tip=UsdGeom.Cone.Define(c['simulation'].stage,overlay+'/NetForceTip')
    tip.CreateRadiusAttr(.008);tip.CreateHeightAttr(.03);tip.CreateDisplayColorAttr([Gf.Vec3f(1.,.05,.8)])
    UsdGeom.XformCommonAPI(tip).SetTranslate(Gf.Vec3d(0.,0.,.175))
    ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(.85,-1.,2.),target=(0.,0.,1.25))
    window=ui.Window('Thrust Model Audit',width=460,height=320)
    with window.frame:
        with ui.VStack(spacing=7):
            ui.Label('Physics: combined wrench at base_link COM',word_wrap=True)
            ui.Label('Cyan: baseline virtual points +/-0.10 m',word_wrap=True)
            ui.Label('Orange: candidate +/-0.13 m, same channel order',word_wrap=True)
            ui.Label('Green: image-estimated hubs (+/-4 mm XY uncertainty)',word_wrap=True)
            ui.Label('Magenta: net-force point/direction at base COM (schematic)',word_wrap=True)
            ui.Label('Visual hubs and prop link origins are not force application points.',word_wrap=True)
            ui.Label('Default retained: baseline010 | asset orientation unchanged',word_wrap=True)
            ui.Label('Stock ARL uses 0.13 m, but different channel/yaw mapping.',word_wrap=True)
            ui.Label('Markers follow base_link; display only, no collisions',word_wrap=True)
    # Retain the window reference through the GUI hold loop.
    c['flight'].audit_window=window
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    for _ in range(10):c['physics_step'](c['source_sample'](c['leader_home']))
    capture_path=Path(tempfile.gettempdir())/'thrust_application_audit_view.png'
    capture_viewport_to_file(get_active_viewport(),str(capture_path))
    for _ in range(30):c['physics_step'](c['source_sample'](c['leader_home']))
    if capture_path.exists():shutil.copy2(capture_path,out/'audit_view.png')
