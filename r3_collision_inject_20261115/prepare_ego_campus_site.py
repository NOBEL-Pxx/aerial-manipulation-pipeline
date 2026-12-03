"""Read-only campus launch-site candidates. No robot/asset edits or planner input."""
import json
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics
ROOT=Path(__file__).resolve().parent.parent
path=Path('C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd')
stage=Usd.Stage.Open(str(path));cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','proxy'])
meshes=[];colliders=[]
for prim in stage.Traverse():
    if not (prim.IsA(UsdGeom.Mesh) or prim.HasAPI(UsdPhysics.CollisionAPI)):continue
    bound=cache.ComputeWorldBound(prim).ComputeAlignedRange()
    lo=np.asarray(bound.GetMin());hi=np.asarray(bound.GetMax());size=hi-lo
    # Reject empty/sentinel bounds explicitly. This campus file has resolved
    # mesh vertices; this method is not used for unresolved robot references.
    if not (np.isfinite(np.r_[lo,hi]).all() and (size>=0).all() and (np.abs(np.r_[lo,hi])<10000).all()):continue
    row=dict(path=str(prim.GetPath()),lo=lo.tolist(),hi=hi.tolist(),distance_xy=float(np.linalg.norm((lo+hi)[:2]/2)))
    if prim.HasAPI(UsdPhysics.CollisionAPI):colliders.append(row)
    elif size[2]>5 and min(size[:2])>4 and max(size[:2])<150:meshes.append(row)
out=ROOT/'results/ego_campus_preflight_20261203';out.mkdir(exist_ok=True)
data=dict(campus=str(path),visual_candidates=sorted(meshes,key=lambda r:r['distance_xy'])[:10],
          collider_candidates=sorted(colliders,key=lambda r:r['distance_xy'])[:10],
          status='planning only; launch-site geometry and rendered facade still require verification')
(out/'site_candidates.json').write_text(json.dumps(data,indent=2),encoding='utf-8')
visual=data['visual_candidates'][0];solid=data['collider_candidates'][0]
cx=(visual['lo'][0]+visual['hi'][0])/2
home=[cx,solid['hi'][1]+12.,1.3];goal=[cx,solid['hi'][1]+4.,1.3]
site=dict(campus=str(path),home=home,goal=goal,facade=[cx,visual['hi'][1],1.48],
          obstacle=[cx,home[1]-4.,2.],obstacle_size=[1.2,1.2,4.],
          visual_target=visual['path'],collision_target=solid['path'],
          selection='short-range pad north of nearest facade; no flight from original campus origin')
(out/'selected_site.json').write_text(json.dumps(site,indent=2),encoding='utf-8')
print(json.dumps(site,indent=2))
