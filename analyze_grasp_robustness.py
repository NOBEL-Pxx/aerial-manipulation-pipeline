"""Aggregate all valid trials; keep grasp, hold hover, trajectory results distinct."""
import json,csv,hashlib,shutil
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).parent;OUT=ROOT/'results/grasp_robustness'
from run_grasp_robustness import CASES
results=json.loads((OUT/'results.json').read_text())
groups=[]
for case in CASES:
    name=case[0];trials=[r for r in results if r.get('case')==name and 'error' not in r]
    if len(trials)!=3:raise RuntimeError('Missing valid trials '+name)
    failure_phases=[]
    for r in trials:
        folder=OUT/name/('repeat_%d'%r['repeat']);a=np.load(folder/'data.npz')['data']
        lost=np.flatnonzero(a[:,4]<r['initial_object'][2]-.01)
        first=int(a[lost[0],1]) if len(lost) else None
        if not r['grasp_pass']:failure_phases.append(first)
        r['first_object_drop_phase']=first
    groups.append(dict(case=name,mass_g=case[1]*1000,size_mm=case[2]*1000,friction=case[3],controlled_pair=case[4],
        repeats=3,grasp_success=sum(r['grasp_pass'] for r in trials),
        hold_hover_success=sum(r['hold_hover_pass'] for r in trials),
        lift_tracking_success=sum(r['hover_pass'] for r in trials),
        strict_combined_success=sum(r['combined_pass'] for r in trials),
        min_lift_mm=min(r['lift_min_mm'] for r in trials),
        max_relative_hold_slip_mm=max(r['relative_downward_slip_max_mm'] for r in trials),
        min_bilateral_contact_pct=min(r['bilateral_contact_pct'] for r in trials),
        max_force_N=max(r['peak_contact_force_N'] for r in trials),
        max_hold_z_error_mm=max(r['hold_height_error_max_mm'] for r in trials),
        max_lift_hold_z_error_mm=max(r['lift_hold_height_error_max_mm'] for r in trials),
        max_lift_hold_tilt_deg=max(r['lift_hold_tilt_max_deg'] for r in trials),
        max_saturation_pct=max(r['saturation_pct'] for r in trials),
        failure_first_drop_phases=str(failure_phases)))
(OUT/'summary.json').write_text(json.dumps(groups,indent=2),encoding='utf-8')
with (OUT/'summary.csv').open('w',newline='',encoding='utf-8-sig') as f:
    writer=csv.DictWriter(f,fieldnames=list(groups[0]));writer.writeheader();writer.writerows(groups)
fig,axes=plt.subplots(2,2,figsize=(13,8));labels=[r['case'] for r in groups];x=np.arange(len(groups))
axes[0,0].bar(x,[r['grasp_success']/3 for r in groups]);axes[0,0].set_ylabel('Grasp success fraction (n=3)')
axes[0,1].bar(x,[r['min_lift_mm'] for r in groups]);axes[0,1].axhline(80,color='red',linestyle='--');axes[0,1].set_ylabel('Minimum lift (mm)')
axes[1,0].plot(x,[r['max_hold_z_error_mm'] for r in groups],'o-',label='Stationary hold')
axes[1,0].plot(x,[r['max_lift_hold_z_error_mm'] for r in groups],'x-',label='Lift + hold tracking');axes[1,0].axhline(5,color='red',linestyle='--');axes[1,0].set_ylabel('UAV z error (mm)');axes[1,0].legend()
axes[1,1].bar(x,[r['max_force_N'] for r in groups]);axes[1,1].axhline(4,color='red',linestyle='--');axes[1,1].set_ylabel('Peak finger contact force (N)')
for ax in axes.flat:ax.set_xticks(x,labels,rotation=45,ha='right');ax.grid(axis='y',alpha=.25)
fig.tight_layout();fig.savefig(OUT/'robustness.png',dpi=160);plt.close(fig)
for name in ('legacy_base','pair_mu100','pair_mu050'):
    a=np.load(OUT/name/'repeat_0/data.npz')['data'];fig,axes=plt.subplots(2,1,figsize=(9,6),sharex=True)
    axes[0].plot(a[:,0],a[:,4],label='Payload z');axes[0].set_ylabel('Height (m)');axes[0].legend()
    axes[1].plot(a[:,0],a[:,15],label='Fixed normal');axes[1].plot(a[:,0],a[:,16],label='Moving normal');axes[1].set(xlabel='Time (s)',ylabel='Normal force (N)');axes[1].legend()
    for ax in axes:
        for phase in (2,3,4):
            t=a[a[:,1]==phase,0];ax.axvspan(t[0],t[-1],color={2:'orange',3:'blue',4:'green'}[phase],alpha=.08)
        ax.grid(alpha=.25)
    fig.suptitle(name+' | close=orange, lift=blue, hold=green');fig.tight_layout();fig.savefig(OUT/(name+'_trace.png'),dpi=160);plt.close(fig)
print(json.dumps(groups,indent=2))
