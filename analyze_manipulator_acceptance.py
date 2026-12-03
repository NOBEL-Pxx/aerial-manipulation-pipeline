"""Archive measured gripper/trigger/contact acceptance alongside altitude curves."""
import json
from pathlib import Path
import shutil
import hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
BASE=Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
OUT=Path(__file__).parent/'results'/'manipulator_acceptance_2026-11-06'
OUT.mkdir(exist_ok=True)
a=np.load(BASE/'teleop_gripper_test.npz')['data']
b=np.load(BASE/'trigger_end_to_end.npz')['data']
p=np.load(BASE/'physical_grasp_data.npz')['data']
summary={
 'gripper':dict(open_mm=float(a[119,9]),closed_mm=float(a[359,9]),
               half_mm=float(a[-300:,9].mean()),half_drift_mm=float(np.ptp(a[-300:,9])),
               closure_rebound_mm=float(np.nanmax(np.maximum(np.diff(a[120:240,9]),0)))),
 'trigger':dict(start_deg=float(b[59,2]),end_deg=float(b[-1,2]),
               closed_mm=float(b[59,10]),open_mm=float(b[-1,10]),arm_error_rad=float(b[:,11].max()))}
hold=p[p[:,1]==4]
summary['physical_grasp']=dict(hold_s=len(hold)/60.,min_lift_mm=float((hold[:,4].min()-1.01500046)*1000),
  hold_height_peak_to_peak_mm=float(np.ptp(hold[:,4])*1000),
  hold_slip_mm=float((hold[0,4]-hold[-1,4])*1000),
  bilateral_contact_percent=float(np.all(hold[:,15:]>.01,axis=1).mean()*100),
  peak_normal_forces_N=p[:,15:].max(0).tolist(),hold_mean_normal_forces_N=hold[:,15:].mean(0).tolist())
(OUT/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
fig,axes=plt.subplots(2,2,figsize=(12,7))
axes[0,0].plot(a[:,0],a[:,9]); axes[0,0].set(title='Actual aperture in defined contact patch',xlabel='Time (s)',ylabel='Opening (mm)')
axes[0,1].plot(b[:,0],b[:,1],label='Command');axes[0,1].plot(b[:,0],b[:,2],label='Measured leader');axes[0,1].legend();axes[0,1].set(xlabel='Time (s)',ylabel='Trigger (deg)')
axes[1,0].plot(p[:,0],(p[:,4]-1.01500046)*1000);axes[1,0].set(title='Dynamic payload lift',xlabel='Time (s)',ylabel='Lift (mm)')
axes[1,1].plot(p[:,0],p[:,15],label='Fixed finger');axes[1,1].plot(p[:,0],p[:,16],label='Moving finger');axes[1,1].legend();axes[1,1].set(xlabel='Time (s)',ylabel='Normal contact force (N)')
for ax in axes.flat:ax.grid(alpha=.3)
fig.tight_layout();fig.savefig(OUT/'acceptance.png',dpi=160)
for name in ('teleop_gripper_test.npz','trigger_end_to_end.npz','physical_grasp_data.npz',
             'physical_grasp.png','gripper_surface_calibration.npz','hover_arm_v2.npz'):
    shutil.copy2(BASE/name,OUT/name)
for path in [*BASE.glob('hover_diag_*.npz'),*BASE.glob('hover_v2_diag_*.npz')]:
    shutil.copy2(path,OUT/path.name)
source=Path(__file__).parent
snapshot=OUT/'source'
snapshot.mkdir(exist_ok=True)
for name in ('teleop_m1.py','teleop_gripper.py','teleop_sources.py','leader_handle.py',
             'gripper_metrology.py','hover_ctrl_v2.py','physical_grasp.py','diag_hover_error.py'):
    shutil.copy2(source/name,snapshot/name)
for name in ('actual_trigger_chain_final_console.log','physical_grasp_gui_console.log',
             'calibrated_trigger_final_console.log','hover_v2_final_configuration_console.log'):
    if (source/'results'/name).exists():shutil.copy2(source/'results'/name,OUT/name)
hashes={str(path.relative_to(OUT)):hashlib.sha256(path.read_bytes()).hexdigest()
        for path in OUT.rglob('*') if path.is_file() and path.name not in ('sha256.json','analysis_console.json')}
(OUT/'sha256.json').write_text(json.dumps(hashes,indent=2),encoding='utf-8')
print(json.dumps(summary,indent=2))
