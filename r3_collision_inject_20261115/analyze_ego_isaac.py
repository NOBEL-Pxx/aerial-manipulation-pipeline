"""Post-hoc independent route and fixture-clearance audit; never sends controls."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
root=Path(__file__).resolve().parent.parent
out=root/'results'/sys.argv[1]
rows=[json.loads(x) for x in (out/'trace.jsonl').read_text().splitlines()]
p=np.array([r['p'] for r in rows]);ref=np.array([r['ref'] for r in rows]);t=np.array([r['t'] for r in rows])
R=Rotation.from_quat([r['quaternion_xyzw'] for r in rows]).as_matrix()
extents=.25*np.abs(R).sum(axis=2)
metric=dict(path_length_m=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum()),
    altitude_min_max_m=[float(p[:,2].min()),float(p[:,2].max())],
    minimum_allocation_scale=float(min(r['scale'] for r in rows)),
    reference_tracking_rms_m=float(np.sqrt(np.mean(np.sum((p-ref)**2,axis=1)))))
protocol=json.loads((out/'protocol.json').read_text())
fixture=protocol['mission']!='roundtrip'
center=np.array(protocol.get('obstacle_center_world',[0.,4.,2.]))
if fixture:
    # AABB of the rotating 0.5 m collision cube conservatively encloses that
    # collider. This is discrete-time body-only clearance, not whole-arm proof.
    gap=np.maximum(np.abs(p-center)-extents-[.6,.6,2.],0.)
    metric['sampled_base_aabb_obstacle_clearance_lower_bound_m']=float(np.linalg.norm(gap,axis=1).min())
    if (out/'initial_rgbd.npz').exists():
        points=np.load(out/'initial_rgbd.npz')['points']
        distance=np.linalg.norm(np.maximum(np.abs(points-center)-[.6,.6,2.],0.),axis=1)
        metric['initial_depth_points_within_5cm_of_obstacle']=int((distance<.05).sum())
(out/'route_audit.json').write_text(json.dumps(metric,indent=2))
fig,axs=plt.subplots(1,2,figsize=(11,4.5))
axs[0].plot(ref[:,0],ref[:,1],'--',label='EGO reference',alpha=.65)
axs[0].plot(p[:,0],p[:,1],label='PhysX actual',linewidth=1.3)
if fixture:
    axs[0].add_patch(Rectangle((center[0]-.6,center[1]-.6),1.2,1.2,color='tomato',alpha=.6,label='Unmapped obstacle'))
    if protocol.get('site'):
        face=protocol['site']['facade'];axs[0].plot([face[0]-3,face[0]+3],[face[1],face[1]],color='royalblue',linewidth=4,label='Inspection facade')
    else:axs[0].plot([-3,3],[9.9,9.9],color='royalblue',linewidth=4,label='Inspection facade')
axs[0].set(xlabel='World X (m)',ylabel='World Y (m)',title='Actual executed route')
axs[0].axis('equal');axs[0].grid(alpha=.2);axs[0].legend(fontsize=8)
axs[1].plot(t,p[:,2],label='Actual altitude');axs[1].plot(t,ref[:,2],'--',label='Reference altitude')
axs[1].set(xlabel='Physics time (s)',ylabel='Z (m)',title='Altitude and handoff response')
axs[1].grid(alpha=.2);axs[1].legend(fontsize=8)
fig.tight_layout();fig.savefig(out/'route_audit.png',dpi=160);plt.close(fig)
print(json.dumps(metric,indent=2))
