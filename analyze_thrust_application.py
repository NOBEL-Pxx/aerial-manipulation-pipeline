"""Numerical audit of actual dispatch, parameter provenance and model mapping."""
from pathlib import Path
import ast,json,shutil,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from thrust_models import get_model
ROOT=Path(__file__).parent;OUT=ROOT/'results/thrust_application'
d=json.loads((OUT/'audit.json').read_text())
baseline=get_model()['allocation']
old=np.array([[1,1,1,1],[.1,-.1,.1,-.1],[.1,.1,-.1,-.1],[.07,-.07,-.07,.07]],dtype='float32')
assert np.array_equal(old,baseline)
official=np.asarray(d['official']['allocation_matrix'])
official_xy=np.column_stack([-official[4],official[3]])
virtual=get_model()['points_body_m'][:,:2]
permutation=[int(np.flatnonzero(np.all(np.sign(official_xy)==np.sign(p),axis=1))[0]) for p in virtual]
reordered=official[[2,3,4,5]][:,permutation]
candidate=get_model('candidate013_same_channels')['allocation']
dispatch_error=[];force_error=[];torque_error=[]
for row in d['records']:
    measured=np.r_[row['applied_delta_force_per_body'][0][2],row['applied_delta_torque_per_body'][0]]
    dispatch_error.append(float(abs(measured-row['expected_delta_wrench']).max()))
    force_error.append(float(abs(measured[0]-row['expected_delta_wrench'][0])))
    torque_error.append(float(abs(measured[1:]-row['expected_delta_wrench'][1:]).max()))
report=dict(default_model='baseline010',default_allocation_bitwise_unchanged=True,
    actuator_application=d['actual_application'],official_to_our_spatial_order=permutation,
    official_reordered=reordered.tolist(),candidate_same_channels=candidate.tolist(),
    reordered_official_rp_match=bool(np.allclose(reordered[1:3],candidate[1:3])),
    reordered_official_yaw_is_negative=bool(np.allclose(reordered[3],-candidate[3])),
    max_dispatch_wrench_error=max(dispatch_error),
    max_force_dispatch_error_N=max(force_error),max_torque_dispatch_error_Nm=max(torque_error),
    all_nonbase_commanded_force_and_torque_zero=all(r['nonbase_force_max']==0 and r['nonbase_torque_max']==0 for r in d['records']),
    decision='explicit parameterization; retain baseline010 default; candidate013 is sensitivity model only',
    asset_orientation_changed=False,USD_modified=False)
def method(path,name):
    cls=next(n for n in ast.parse(path.read_text(encoding='utf-8')).body if isinstance(n,ast.ClassDef) and n.name=='FlightController')
    return ast.dump(next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name==name))
report['flight_apply_AST_unchanged']=method(ROOT/'teleop_m1.py','apply')==method(ROOT/'results/grip_compliance_v1/teleop_m1.py','apply')
report['nonsaturated_torque_closed_map_error']={name:float(abs(get_model(name)['allocation'][1:]@np.linalg.pinv(get_model(name)['allocation'][1:])-np.eye(3)).max())
    for name in ('baseline010','candidate013_same_channels')}
(OUT/'validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
fig,axes=plt.subplots(1,2,figsize=(11,4))
for model,color in [('baseline010','tab:blue'),('candidate013_same_channels','tab:orange')]:
    rows=[r for r in d['records'] if r['model']==model and r['trial'].startswith('motor_')]
    for ax,axis,title in zip(axes,[0,1],['Roll torque per +0.1 N motor pulse','Pitch torque per +0.1 N motor pulse']):
        ax.plot(range(4),[r['applied_delta_torque_per_body'][0][axis] for r in rows],'o-',label=model,color=color)
        ax.set(title=title,xlabel='Virtual motor index',ylabel='Torque increment (Nm)',xticks=range(4));ax.grid(alpha=.3)
axes[0].legend(fontsize=8);fig.tight_layout();fig.savefig(OUT/'pulse_comparison.png',dpi=160)
source=OUT/'source';source.mkdir(exist_ok=True)
for name in ('teleop_m1.py','thrust_models.py','probe_thrust_application.py','analyze_thrust_application.py'):
    shutil.copy2(ROOT/name,source/name)
shutil.copy2(Path(d['official_file']),source/'installed_official_arl_robot_1.py')
for name in ('thrust_application_audit.log','thrust_baseline_regression.log'):
    shutil.copy2(ROOT/'results'/name,OUT/name)
for name in ('thrust_application_audit_final.log','thrust_application_gui_final.log'):
    if (ROOT/'results'/name).exists():shutil.copy2(ROOT/'results'/name,OUT/name)
shutil.copy2(ROOT/'README_thrust_model.md',OUT/'README.md')
asset=Path(r'C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\assets\mounted_arl_so101_down.usd')
(OUT/'asset_input.json').write_text(json.dumps(dict(path=str(asset),
    sha256=hashlib.sha256(asset.read_bytes()).hexdigest(),orientation_edits_in_this_task=False),indent=2),encoding='utf-8')
geometry=json.loads((ROOT/'results/azimuth/prop_levels_centers.json').read_text())
fig,ax=plt.subplots(figsize=(7,6))
for model,color in [('baseline010','tab:cyan'),('candidate013_same_channels','tab:orange')]:
    xy=get_model(model)['points_body_m'][:,:2]
    ax.scatter(xy[:,0],xy[:,1],s=65,label=model,color=color)
    for i,p in enumerate(xy):ax.annotate(str(i),p,xytext=(5,5),textcoords='offset points')
xy=np.array([[p['x'],p['y']] for p in geometry['props']])
ax.errorbar(xy[:,0],xy[:,1],xerr=.004,yerr=.004,fmt='o',label='Image hubs (+/-4 mm)',color='green')
ax.scatter([0],[0],s=100,marker='x',color='magenta',label='Actual net force: base COM')
ax.set(xlabel='Body x (m)',ylabel='Body y (m)',title='Equivalent force lines vs visual hub geometry',xlim=(-.18,.18),ylim=(-.18,.18))
ax.set_aspect('equal');ax.grid(alpha=.3);ax.legend(fontsize=8);fig.tight_layout();fig.savefig(OUT/'point_comparison.png',dpi=160)
hashes={str(p.relative_to(OUT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in OUT.rglob('*') if p.is_file() and p.name!='sha256.json'}
(OUT/'sha256.json').write_text(json.dumps(hashes,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))
