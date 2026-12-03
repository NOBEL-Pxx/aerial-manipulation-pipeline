"""Matched physical grasp comparison; separate force-step/release from grasp."""
from pathlib import Path
import json
import shutil
import hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
BASE=Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat')
ROOT=Path(__file__).parent
OUT=ROOT/'results'/'grip_compliance_v1'
OUT.mkdir(exist_ok=True)
fig,axes=plt.subplots(2,2,figsize=(12,7))
summary={}
for mode in ('rigid','compliant'):
    source=BASE/f'physical_grasp_{mode}_data.npz'
    loaded=np.load(source)
    all_data=loaded['data']
    a=all_data[all_data[:,1]<=4]
    hold=a[a[:,1]==4]
    pre=a[a[:,1]==0]
    z0=float(pre[-1,4])
    summary[mode]=dict(peak_force_N=a[:,15:17].max(0).tolist(),
        mean_hold_force_N=hold[:,15:17].mean(0).tolist(),
        min_lift_mm=float((hold[:,4].min()-z0)*1000),
        hold_slip_mm=float((hold[0,4]-hold[-1,4])*1000),
        hold_height_peak_to_peak_mm=float(np.ptp(hold[:,4])*1000),
        bilateral_contact_percent=float(np.all(hold[:,15:17]>.01,axis=1).mean()*100),
        hold_arm_error_rad=float(hold[:,18].max()))
    np.savez(OUT/f'{mode}_grasp.npz',data=a,columns=loaded['columns'])
    axes[0,0].plot(a[:,0],a[:,15:17].max(1),label=mode)
    axes[0,1].plot(a[:,0],a[:,18],label=mode)
    axes[1,0].plot(a[:,0],(a[:,4]-z0)*1000,label=mode)
    if mode=='compliant':
        np.savez(OUT/'force_step_release.npz',data=all_data,columns=loaded['columns'])
        test=all_data[all_data[:,1]>=5]
        if len(test):
            axes[1,1].plot(test[:,0],test[:,15],label='Fixed jaw')
            axes[1,1].plot(test[:,0],test[:,16],label='Moving jaw')
            steps=test[test[:,1]==5]
            summary['force_steps_N']=[steps[i*180+120:(i+1)*180,15:17].mean(0).tolist() for i in range(3)]
            released=test[test[:,1]==6]
            summary['release']=dict(drop_mm=float((steps[-1,4]-released[-1,4])*1000),
                 final_forces_N=released[-1,15:17].tolist(),final_angle_rad=float(released[-1,14]))
axes[0,0].set(title='Contact peak across jaws',ylabel='Normal force (N)')
axes[0,1].set(title='Five-arm-joint tracking error',ylabel='Error (rad)')
axes[1,0].set(title='Dynamic payload lift',ylabel='Lift (mm)')
axes[1,1].set(title='Force steps 0.6 / 1.2 / 1.0 N, then release',ylabel='Normal force (N)')
for ax in axes.flat:ax.set_xlabel('Time (s)');ax.grid(alpha=.3);ax.legend()
fig.tight_layout();fig.savefig(OUT/'comparison.png',dpi=160)
(OUT/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
for name in ('teleop_m1.py','physical_grasp.py','grip_compliance.py','teleop_gripper.py'):
    shutil.copy2(ROOT/name,OUT/name)
for name in ('grip_compliance_trial1.log','grip_rigid_matched.log','grip_compliance_gui.log','grip_compliance_force_response.log'):
    shutil.copy2(ROOT/'results'/name,OUT/name)
shutil.copy2(BASE/'physical_grasp_compliant.png',OUT/'physical_grasp_compliant.png')
hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in OUT.iterdir() if p.is_file() and p.name!='sha256.json'}
(OUT/'sha256.json').write_text(json.dumps(hashes,indent=2),encoding='utf-8')
print(json.dumps(summary,indent=2))
