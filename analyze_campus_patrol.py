"""Plot actual flight evidence, not only the planned perimeter."""
from pathlib import Path
import argparse
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

p=argparse.ArgumentParser()
p.add_argument('--trace',default=r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\campus_patrol_trace.npz')
p.add_argument('--output',default=r'C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\campus_patrol')
args=p.parse_args()
data=np.load(args.trace)
a,route=data['trace'],data['route']
lap=a[a[:,1]>=2]
center=(route[:,:2].min(0)+route[:,:2].max(0))/2
angle=np.unwrap(np.arctan2(lap[:,3]-center[1],lap[:,2]-center[0]))
distance=float(np.linalg.norm(np.diff(a[:,2:5],axis=0),axis=1).sum())
metrics=dict(actual_total_distance_m=distance,total_physics_time_s=float(a[-1,0]),
             winding_degrees=float(np.degrees(angle[-1]-angle[0])),
             max_cross_track_m=float(np.nanmax(lap[:,12])),
             max_speed_mps=float(np.linalg.norm(a[:,5:8],axis=1).max()),
             motor_scale_min=float(a[:,-1].min()),
             motor_scaled_frame_pct=float(100*np.mean(a[:,-1]<.999)),
             minimum_building_box_distance_m=float(a[:,13].min()))
out=Path(args.output)
out.mkdir(parents=True,exist_ok=True)
fig,ax=plt.subplots(1,2,figsize=(12,5))
ax[0].plot(route[:,0],route[:,1],'--',label='Planned perimeter')
ax[0].plot(a[:,2],a[:,3],label='Actual flight')
ax[0].scatter([0],[0],label='Launch site')
ax[0].set_aspect('equal');ax[0].legend();ax[0].set_xlabel('East (m)');ax[0].set_ylabel('North (m)')
ax[1].plot(a[:,0],a[:,4]);ax[1].set_xlabel('Physics time (s)');ax[1].set_ylabel('Altitude (m)')
for axis in ax: axis.grid(alpha=.3)
fig.tight_layout();fig.savefig(out/'actual_patrol.png',dpi=150)
with open(out/'metrics.json','w',encoding='utf-8') as f: json.dump(metrics,f,indent=2)
print(json.dumps(metrics,indent=2))
