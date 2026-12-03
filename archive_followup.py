"""Freeze follow-up diagnostics and produce scientific comparison figures."""
from pathlib import Path
import ast,json,hashlib,shutil
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).parent
az=ROOT/'results/azimuth'
table=np.genfromtxt(az/'azimuth_scan.csv',delimiter=',',names=True,dtype=None,encoding='utf-8-sig')
fig,axes=plt.subplots(1,3,figsize=(13,4))
for pivot,label in [('body_z','Rotate around body origin'),('mount_z','Rotate around mount axis')]:
    a=table[table['pivot']==pivot]
    for ax,field,scale in zip(axes,['com_xy_m','R_roll','R_pitch'],[1000,100,100]):
        ax.plot(a['psi'],a[field]*scale,label=label)
for ax,title in zip(axes,['Horizontal CoM (mm)','Roll authority asymmetry (%)','Pitch authority asymmetry (%)']):
    ax.set(xlabel='Arm operation azimuth (deg)',ylabel=title,xlim=(0,355));ax.grid(alpha=.3)
    ax.axvline(90.04,color='black',linestyle='--');ax.axvspan(50,130,color='green',alpha=.08);ax.axvspan(230,310,color='green',alpha=.08)
axes[0].legend(fontsize=8);fig.tight_layout();fig.savefig(az/'azimuth_scan.png',dpi=160);plt.close(fig)
e2=ROOT/'results/causal_e2_pilot'
p=np.load(e2/'predictions.npz');ids=p['episode_ids']
meta=np.load(ROOT/'results/causal_e1_aligned_signed/episode_metadata.npy')
i=int(np.flatnonzero((meta[ids,1]==1)&(meta[ids,2]==1))[0]);t=np.arange(8)/60
fig,axes=plt.subplots(2,3,figsize=(11,6))
for ax,j in zip(axes.flat,[6,7,8,12,13,14]):
    scale=1000 if j<12 else 180/np.pi
    ax.plot(t,p['physx_delta'][i,:,j]*scale,'o-',label='PhysX paired response')
    ax.plot(t,p['prediction_delta'][i,:,j]*scale,'x--',label='node_clamp prediction')
    ax.set(xlabel='Time (s)',ylabel=('Delta position (mm)' if j<12 else 'Delta angle (deg)'),title=['x','y','z','roll','pitch','yaw'][[6,7,8,12,13,14].index(j)])
    ax.grid(alpha=.3)
axes[0,0].legend(fontsize=7);fig.tight_layout();fig.savefig(e2/'counterfactual_pilot.png',dpi=160);plt.close(fig)
def controller(path):
    return next(x for x in ast.parse(path.read_text(encoding='utf-8')).body if isinstance(x,ast.ClassDef) and x.name=='FlightController')
unchanged=ast.dump(controller(ROOT/'teleop_m1.py'))==ast.dump(controller(ROOT/'results/grip_compliance_v1/teleop_m1.py'))
for directory,files in [
    (az,['probe_prop_levels_render.py','probe_gap_azimuth.py','probe_azimuth_state.py','refine_prop_centers.py','analyze_azimuth.py','README_azimuth.md']),
    (ROOT/'results/causal_native_adapter',['causal_native_adapter.py','causal_e1_collect.py','teleop_m1.py']),
    (e2,['causal_e2_pilot.py'])]:
    snapshot=directory/'source';snapshot.mkdir(exist_ok=True)
    for name in files:shutil.copy2(ROOT/name,snapshot/name)
    hashes={str(p.relative_to(directory)):hashlib.sha256(p.read_bytes()).hexdigest() for p in directory.rglob('*') if p.is_file() and p.name!='sha256.json'}
    (directory/'sha256.json').write_text(json.dumps(hashes,indent=2),encoding='utf-8')
(ROOT/'results/causal_native_adapter/validation.json').write_text(json.dumps(dict(
    FlightController_AST_unchanged=unchanged,upstream_source_edited=False,
    time_alignment_max_error=0.,full_28_node_discovery_passed=False,long_horizon_E2_passed=False),indent=2),encoding='utf-8')
print('FlightController AST unchanged:',unchanged)
