"""Static, unsaved installation comparison. No physical asset is modified."""
import os,time,json,math
from pathlib import Path
os.environ['OMNI_KIT_ACCEPT_EULA']='YES'
from isaacsim import SimulationApp
APP=SimulationApp({'headless':False,'width':1600,'height':920})
try:
    import omni.usd,omni.timeline,omni.ui as ui
    from pxr import UsdGeom,UsdLux,Gf
    from isaacsim.core.rendering_manager import ViewportManager
    timeline=omni.timeline.get_timeline_interface();timeline.stop();timeline.set_auto_update(False)
    context=omni.usd.get_context();context.new_stage();stage=context.get_stage()
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    asset=r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd'
    for name,x,delta in [('Current',-.48,0.),('GapAligned',.48,-90.)]:
        robot=UsdGeom.Xform.Define(stage,'/World/'+name)
        robot.GetPrim().GetReferences().AddReference(asset)
        rx=UsdGeom.Xformable(robot);rx.ClearXformOpOrder();rx.AddTranslateOp().Set(Gf.Vec3d(x,0.,0.))
        base_xf=UsdGeom.Xformable(stage.GetPrimAtPath('/World/'+name+'/base_link'))
        if base_xf.GetResetXformStack():base_xf.SetResetXformStack(False)
        mount=stage.GetPrimAtPath('/World/'+name+'/base_link/MountedArm')
        ops=UsdGeom.Xformable(mount).GetOrderedXformOps()
        orient=next(op for op in ops if op.GetOpType()==UsdGeom.XformOp.TypeOrient)
        old=orient.Get()
        rotate=Gf.Rotation(Gf.Vec3d(0.,0.,1.),delta).GetQuat()
        orient.Set(Gf.Quatf(rotate)*Gf.Quatf(old))
        for axis,color,end in [('x',(1.,.1,.1),(.32,0.,0.)),('y',(.1,.8,.1),(0.,.32,0.))]:
            curve=UsdGeom.BasisCurves.Define(stage,'/World/'+name+'/Guide_'+axis)
            curve.CreateTypeAttr('linear');curve.CreateCurveVertexCountsAttr([2])
            curve.CreatePointsAttr([Gf.Vec3f(0.,0.,-.32),Gf.Vec3f(end[0],end[1],-.32)])
            curve.CreateWidthsAttr([.004,.004]);curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdLux.DomeLight.Define(stage,'/World/Dome').CreateIntensityAttr(2200.)
    ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(.9,-1.5,1.3),target=(0.,0.,-.05))
    window=ui.Window('Mount yaw: current vs 90-degree alternative',width=480,height=320)
    with window.frame:
        with ui.VStack(spacing=8):
            ui.Label('LEFT: current arm operation +Y (about 90 deg)',word_wrap=True)
            ui.Label('RIGHT: arm rotated -90 deg about mount Z, toward gap +X',word_wrap=True)
            ui.Label('Red guide: +X / gap direction | Green guide: +Y',word_wrap=True)
            ui.Label('Static placement comparison only. No physics acceptance implied.',word_wrap=True)
            ui.Label('Original USD, controller and robustness-test orientation unchanged.',word_wrap=True)
            ui.Button('Top view',clicked_fn=lambda:ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(.001,-.001,2.4),target=(0.,0.,0.)))
            ui.Button('Overview',clicked_fn=lambda:ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(.9,-1.5,1.3),target=(0.,0.,-.05)))
    out=Path(__file__).parent/'results/mount_yaw90_preview';out.mkdir(exist_ok=True)
    import tempfile,shutil
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    for _ in range(40):APP.update()
    cache=UsdGeom.XformCache();check={}
    for name in ('Current','GapAligned'):
        path='/World/'+name+'/base_link/MountedArm/SO101/'
        shoulder=cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path+'shoulder')).ExtractTranslation()
        gripper=cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path+'gripper')).ExtractTranslation()
        base=cache.GetLocalToWorldTransform(stage.GetPrimAtPath('/World/'+name+'/base_link')).ExtractTranslation()
        vector=gripper-shoulder
        check[name]=dict(base=list(base),shoulder=list(shoulder),gripper=list(gripper),
            operation_angle_deg=math.degrees(math.atan2(vector[1],vector[0]))%360)
    (out/'preview_geometry.json').write_text(json.dumps(check,indent=2),encoding='utf-8')
    print(json.dumps(check,indent=2),flush=True)
    temp=Path(tempfile.gettempdir())/'mount_yaw90_preview.png'
    capture_viewport_to_file(get_active_viewport(),str(temp))
    for _ in range(30):APP.update()
    if temp.exists():shutil.copy2(temp,out/'comparison.png')
    end=time.monotonic()+1800
    while APP.is_running() and time.monotonic()<end:
        if timeline.is_playing():timeline.stop()
        APP.update();time.sleep(1/60)
except Exception:
    import traceback;traceback.print_exc()
finally:APP.close()
