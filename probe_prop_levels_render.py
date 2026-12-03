"""Pixel-only propeller-plane metrology; no USD bounding boxes.

Four horizontal views are attempted; occluded views are rejected. Full top view
supports explicit hub-pixel verification. No geometry coordinates label heights.
"""
import os,math,json,argparse,time
from pathlib import Path
os.environ['OMNI_KIT_ACCEPT_EULA']='YES'
from isaacsim import SimulationApp
PARSER=argparse.ArgumentParser();PARSER.add_argument('--gui',action='store_true');PARSER.add_argument('--hold',type=float,default=1800.)
ARGS=PARSER.parse_args()
APP=SimulationApp({'headless':not ARGS.gui,'width':1280,'height':720})
import numpy as np
import torch
from PIL import Image,ImageDraw
OUT=Path(__file__).parent/'results'/'azimuth';OUT.mkdir(exist_ok=True)
PROPS=['back_left_prop','back_right_prop','front_left_prop','front_right_prop']


def main():
    from pxr import Usd,UsdGeom,UsdLux,Gf
    from isaaclab.assets import AssetBaseCfg
    from isaaclab.sensors import CameraCfg
    from isaaclab.scene import InteractiveScene,InteractiveSceneCfg
    from isaaclab.sim import SimulationContext,SimulationCfg
    import isaaclab.sim as sim
    from isaaclab.sim.utils.stage import use_stage
    from isaaclab.utils import configclass
    from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
    @configclass
    class Scene(InteractiveSceneCfg):
        drone=AssetBaseCfg(prim_path='/World/Drone',spawn=sim.UsdFileCfg(
            usd_path=ISAAC_NUCLEUS_DIR+'/Robots/NTNU/ARL-Robot-1/arl_robot_1.usd'))
        light=AssetBaseCfg(prim_path='/World/Dome',spawn=sim.DomeLightCfg(intensity=2500.))
        camera=CameraCfg(prim_path='/World/MeasureCam',height=720,width=1280,data_types=['rgb'],
                         spawn=sim.PinholeCameraCfg(clipping_range=(.01,100.)))
        top=CameraCfg(prim_path='/World/TopCam',height=640,width=640,data_types=['rgb'],
                         spawn=sim.PinholeCameraCfg(clipping_range=(.01,100.)))
    context=SimulationContext(SimulationCfg(dt=1/60,device='cpu',use_newton_actuators=False,visualizer_cfgs=[]))
    with use_stage(context.stage):
        scene=InteractiveScene(Scene(num_envs=1,env_spacing=6.))
        context.reset();scene.reset()
    import omni.timeline
    omni.timeline.get_timeline_interface().set_auto_update(False)
    context.set_setting('/app/player/playSimulations',False)
    physics=context.physics_sim_view
    root_view=physics.create_rigid_body_view('/World/Drone/base_link')
    transforms=root_view.get_transforms()
    root_pose=(transforms.cpu().numpy() if hasattr(transforms,'cpu') else np.asarray(transforms))[0]
    origin=root_pose[:3].astype(float)
    print('frozen physical root pose',root_pose.tolist(),flush=True)
    stage=context.stage
    # Enumerate visual roots through instance proxies. No vertex/bbox measurement.
    visuals=[p for p in Usd.PrimRange(stage.GetPrimAtPath('/World/Drone'),Usd.TraverseInstanceProxies()) if p.GetName()=='visuals']
    print('visual_roots',[(str(p.GetPath())) for p in visuals],flush=True)
    marker=UsdGeom.Xform.Define(stage,'/World/ScaleMarkers')
    for i,col in enumerate([(1.,0.,0.),(0.,1.,0.),(0.,0.,1.)]):
        sphere=UsdGeom.Sphere.Define(stage,'/World/ScaleMarkers/p%d'%i)
        sphere.CreateRadiusAttr(.004);sphere.CreateDisplayColorAttr([Gf.Vec3f(*col)])
    def visible(name=None):
        for p in visuals:
            match=name is None or ('/'+name+'/') in str(p.GetPath())
            (UsdGeom.Imageable(p).MakeVisible if match else UsdGeom.Imageable(p).MakeInvisible)()
    def render(sensor,path,eye,target,width):
        prim=stage.GetPrimAtPath(path);camera=UsdGeom.Camera(prim)
        camera.GetProjectionAttr().Set('orthographic')
        camera.GetHorizontalApertureAttr().Set(width*10.)
        camera.GetVerticalApertureAttr().Set(width*10.*sensor.cfg.height/sensor.cfg.width)
        d=np.asarray(target)-np.asarray(eye);d=d/np.linalg.norm(d)
        alpha=math.degrees(math.acos(float(-d[2])))
        gamma=math.degrees(math.atan2(float(-d[0]),float(d[1]))) if alpha>1e-6 else 0.
        xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*(np.asarray(eye)+origin)));xf.AddRotateXYZOp().Set(Gf.Vec3f(alpha,0.,gamma))
        for _ in range(2):context.render();sensor.update(1/60,force_recompute=True)
        _=sensor.data.output['rgb']
        for _ in range(8):context.render();sensor.update(1/60,force_recompute=True)
        rgb=sensor.data.output['rgb'];rgb=rgb.torch if hasattr(rgb,'torch') else torch.as_tensor(np.asarray(rgb))
        return rgb[0,:,:,:3].cpu().numpy().astype('uint8')
    records=[]
    for angle in (20.,340.,200.,160.):
        a=math.radians(angle);right=np.array([-math.sin(a),math.cos(a),0.])
        for i,z in enumerate([-.15,.05,.15]):
            p=stage.GetPrimAtPath('/World/ScaleMarkers/p%d'%i)
            UsdGeom.XformCommonAPI(p).SetTranslate(Gf.Vec3d(*(origin+right*(-.33)+[0.,0.,z])))
        eye=[3*math.cos(a),3*math.sin(a),-.08]
        visible()
        full=render(scene['camera'],'/World/MeasureCam',eye,[0.,0.,-.08],1.2)
        Image.fromarray(full).save(OUT/f'prop_levels_side_{int(angle)}.png')
        centers=[]
        for k in range(3):
            rgb=full.astype(float);other=[i for i in range(3) if i!=k]
            mask=(rgb[:,:,k]>100)&(rgb[:,:,k]>rgb[:,:,other].max(2)*1.6)
            expected_u=1280/2-.33/1.2*1280
            mask[:,:int(expected_u-16)]=False;mask[:,int(expected_u+16):]=False
            y,x=np.nonzero(mask)
            if len(x)<10:raise RuntimeError('scale marker missing '+str(k))
            centers.append([float(x.mean()),float(y.mean())])
        ppm=(centers[0][1]-centers[1][1])/.20
        check=(centers[1][1]-centers[2][1])/.10
        error=abs(check/ppm-1)*100
        origin_v=centers[1][1]+.05*ppm
        origin_u=centers[1][0]+.33*ppm
        print('calibration',angle,centers,'px/m',ppm,'check_error%',error,flush=True)
        import cv2
        mask=(full.mean(2)<210).astype('uint8')*255
        mask[:,:int(expected_u+20)]=0
        opened=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((1,55),np.uint8))
        n,labels,stats,cents=cv2.connectedComponentsWithStats(opened)
        candidates=[]
        for (x,y,w,h,area),(u,v) in zip(stats[1:],cents[1:]):
            if 65<w<340 and h<=12 and abs(u-origin_u)>55:
                candidates.append([float(x+(w-1)/2),float(v),int(w),int(h)])
        print('rotor line candidates',angle,candidates,flush=True)
        # Join blade halves split by a motor hub; reject solitary frame lines.
        rows=[]
        for item in candidates:
            for g in rows:
                if abs(item[1]-g[0][1])<6:
                    g.append(item);break
            else:rows.append([item])
        candidates=[]
        for row in rows:
            merged=[]
            for item in sorted(row):
                lo=item[0]-(item[2]-1)/2;hi=item[0]+(item[2]-1)/2
                if merged and lo-merged[-1][1]<20:
                    merged[-1][1]=hi
                else:merged.append([lo,hi,item[1]])
            if len(merged)>=2:
                candidates.extend([[(lo+hi)/2,v,hi-lo+1,3] for lo,hi,v in merged])
        if len(candidates)!=4:
            print('view rejected: occlusion prevents four centers',angle,candidates,flush=True)
            continue
        # Match horizontal ordering to known quadrants, not to link heights.
        xy=np.array([[-.1,.1],[-.1,-.1],[.1,.1],[.1,-.1]])
        order=np.argsort(xy@right[:2])
        byname={PROPS[i]:item for i,item in zip(order,sorted(candidates))}
        measurements=[]
        marked=Image.fromarray(full);draw=ImageDraw.Draw(marked)
        for name in PROPS:
            u,v,span,h=byname[name]
            measurements.append(dict(name=name,u=u,v=v,span_px=span,
                z=(origin_v-v)/ppm,horizontal=(u-origin_u)/ppm))
            draw.ellipse((u-5,v-5,u+5,v+5),outline='red',width=2)
            draw.text((u-70,v-25),name,fill='red')
        marked.save(OUT/f'prop_levels_annotated_{int(angle)}.png')
        records.append(dict(angle=angle,ppm=ppm,scale_error_percent=error,markers=centers,props=measurements))
    visible();UsdGeom.Imageable(marker).MakeInvisible()
    top=render(scene['top'],'/World/TopCam',[0.,0.,3.],[0.,0.,0.],.85)
    Image.fromarray(top).save(OUT/'gap_top_view.png')
    props=[]
    for i,name in enumerate(PROPS):
        chosen=[max([r for r in records if r['angle'] in pair],key=lambda r:r['props'][i]['span_px'])
                for pair in ((20.,200.),(340.,160.))]
        R=np.array([[-math.sin(math.radians(v['angle'])),math.cos(math.radians(v['angle']))] for v in chosen])
        xy=np.linalg.solve(R,np.array([v['props'][i]['horizontal'] for v in chosen]))
        zs=[v['props'][i]['z'] for v in records]
        props.append(dict(name=name,x=float(xy[0]),y=float(xy[1]),z=float(np.mean(zs)),view_z_difference=float(np.ptp(zs)),chosen_angles=[v['angle'] for v in chosen]))
    result=dict(views=records,props=props,delta_z=float(np.ptp([p['z'] for p in props])),
                physical_root_pose=root_pose.tolist(),
                method='calibrated orthographic silhouette, physical root referenced; no bbox')
    (OUT/'prop_levels.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    Image.open(OUT/'prop_levels_side_20.png').save(OUT/'prop_levels_side.png')
    print(json.dumps(result,indent=2),flush=True)
    if ARGS.gui:
        from isaacsim.core.rendering_manager import ViewportManager
        import omni.ui as ui
        ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(1.1,-1.5,.5),target=(0.,0.,0.))
        window=ui.Window('Rotor Level and Gap Inspection',width=430,height=260)
        with window.frame:
            with ui.VStack(spacing=8):
                ui.Label('Measured rotor z range: %.1f to %.1f mm'%(min(p['z'] for p in props)*1000,max(p['z'] for p in props)*1000),word_wrap=True)
                ui.Label('Layer separation: %.2f mm'%(result['delta_z']*1000))
                ui.Label('Top-view opening: 340 to 20 deg; center +X',word_wrap=True)
                ui.Label('Static inspection | physics time paused | no asset changes',word_wrap=True)
                ui.Button('Side view',clicked_fn=lambda:ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(1.5,.4,0.),target=(0.,0.,0.)))
                ui.Button('Overview',clicked_fn=lambda:ViewportManager.set_camera_view('/OmniverseKit_Persp',eye=(1.1,-1.5,.5),target=(0.,0.,0.)))
        deadline=time.monotonic()+ARGS.hold
        while APP.is_running() and time.monotonic()<deadline:
            APP.update();time.sleep(1/60)

try:main()
except Exception:
    import traceback;traceback.print_exc()
finally:APP.close()
