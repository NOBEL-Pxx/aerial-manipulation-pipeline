"""Conditional finite-horizon pose box, shadow only; tracking assumptions unproved."""
import json,math,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
def support_bound(q_xyzw,omega_world,normal,horizon=8.):
    rotation=Rotation.from_quat(q_xyzw);r,p,y=rotation.as_euler('xyz')
    omega=rotation.inv().apply(omega_world)
    limits=[min(math.pi,max(abs(r),.20)+.035+abs(omega[0])*horizon),
            min(math.pi,max(abs(p),.20)+.035+abs(omega[1])*horizon),
            min(math.pi,.05+abs(omega[2])*horizon)]
    intervals=[(-limits[0],limits[0]),(-limits[1],limits[1]),(y-limits[2],y+limits[2])]
    # 1-degree grid plus a rotation-Lipschitz covering remainder. Bound is
    # conservative on the DECLARED Euler box, not proof the trajectory stays in it.
    grids=[np.linspace(a,b,max(2,int(np.ceil((b-a)/math.radians(1)))+1)) for a,b in intervals]
    if np.prod([len(g) for g in grids])>1000000:
        return dict(support_bound_m=math.sqrt(3)*.25,limits_rad=limits,initial_yaw=y,horizon_s=horizon)
    angles=np.stack(np.meshgrid(*grids,indexing='ij'),axis=-1).reshape(-1,3)
    matrices=Rotation.from_euler('xyz',angles).as_matrix()
    n_body=np.einsum('nji,j->ni',matrices,np.array(normal))
    sampled=float((.25*np.abs(n_body).sum(axis=1)).max())
    remainder=math.sqrt(3)*.25*sum((g[1]-g[0])/2 for g in grids)
    return dict(support_bound_m=min(math.sqrt(3)*.25,sampled+remainder),
        sampled_support_m=sampled,grid_cover_remainder_m=remainder,
        limits_rad=limits,initial_yaw=y,horizon_s=horizon)
def save(directory,frame,robot,position,barrier,scale):
    path=Path(directory)/'pose_prediction_before_brake.json'
    if path.exists():return
    from stop_envelope_v1 import predict
    data=robot.data
    q=data.root_quat_w.torch[0].cpu().numpy();w=data.root_ang_vel_w.torch[0].cpu().numpy()
    v=data.root_lin_vel_w.torch[0].cpu().numpy();p=np.array(position);center=np.array(barrier);half=np.array(scale)/2
    lo,hi=center-half,center+half;n=p-np.clip(p,lo,hi);gap=float(np.linalg.norm(n));n/=max(gap,1e-12)
    bound=support_bound(q,w,n);stop=predict(p,v,[lo,hi],float(os.environ.get('WM_COMMAND_DELAY_S','.2')))
    total=stop['corrected_forward_bound_m']+bound['support_bound_m']+.01
    result=dict(frame_before_step=int(frame),quaternion_xyzw=q.tolist(),angular_velocity_world=w.tolist(),
        normal=n.tolist(),initial_gap_m=gap,pose_bound=bound,stop_prediction=stop,
        collision_allowance_m=.01,combined_required_distance_m=total,
        conditional_predicts_no_contact=bool(gap>total),status='SHADOW: conditional tracking box, effective offsets unresolved')
    with path.open('x') as stream:json.dump(result,stream,indent=2);stream.flush();os.fsync(stream.fileno())
