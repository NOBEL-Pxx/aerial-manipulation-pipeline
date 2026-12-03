"""Measured z levels plus exact r cross F authority, fixed collective and yaw.

H2 partition follows sign(u dot p), as requested (front/back half-planes);
it is not silently changed to the cross-product notion of left/right.
"""
from pathlib import Path
import json,csv
import numpy as np
from scipy.optimize import linprog
OUT=Path(__file__).parent/'results'/'azimuth'
d=json.loads((OUT/'physical_state.json').read_text());levels=json.loads((OUT/'prop_levels.json').read_text())
gap=json.loads((OUT/'gap.json').read_text())['gap']
m=np.asarray(d['mass']);p=np.asarray(d['com_pos']);arm=d['arm_indices']
names=['back_left_prop','back_right_prop','front_left_prop','front_right_prop']
xy=np.array([[-.1,.1],[-.1,-.1],[.1,.1],[.1,-.1]])
z=np.array([next(x['z'] for x in levels['props'] if x['name']==n) for n in names])
upper=z>(z.min()+z.max())/2
mass=m.sum();weight=mass*9.81
current=d['operation_angle_deg']
mount=np.array([-.02,0.,.035])
inertia=np.asarray(d['inertia_local']);orient=np.asarray(d['inertia_orientation'])

def candidate(psi,pivot,force_xy=xy):
    a=np.radians(psi-current)
    R=np.array([[np.cos(a),-np.sin(a),0.],[np.sin(a),np.cos(a),0.],[0.,0.,1.]])
    pp=p.copy();pp[arm]=(p[arm]-pivot)@R.T+pivot
    com=(m[:,None]*pp).sum(0)/mass
    side=force_xy@np.array([np.cos(np.radians(psi)),np.sin(np.radians(psi))])
    side[np.abs(side)<1e-12]=0
    side=np.sign(side)
    h2=bool((side==1).sum()==2 and (side==-1).sum()==2 and
            all(upper[side==s].any() and (~upper[side==s]).any() for s in (1,-1)))
    # z is deliberately present. For vertical forces, cross product cancels it.
    r=np.c_[force_xy,z]-com
    moment=np.cross(r,np.array([0.,0.,1.]))
    moment[:,2]+=np.array([.07,-.07,-.07,.07])
    B=np.vstack([np.ones(4),moment.T])
    hover=np.linalg.solve(B,np.array([weight,0.,0.,0.]))
    capacities=[];distributions=[]
    for axis in (1,2):
        constraints=[i for i in range(4) if i!=axis]
        for sign in (1,-1):
            solution=linprog(-sign*B[axis],A_eq=B[constraints],
                b_eq=np.array([weight if i==0 else 0. for i in constraints]),bounds=[(.1,10.)]*4,method='highs')
            if not solution.success:raise RuntimeError(solution.message)
            capacities.append(float(sign*B[axis]@solution.x));distributions.append(solution.x)
    asym=lambda plus,minus:abs(plus-minus)/max(plus,minus)
    distribution=distributions[0]
    tight=int(np.argmax(distribution))
    lower=[names[i] for i,v in enumerate(distribution) if abs(v-.1)<1e-6]
    upper_hit=[names[i] for i,v in enumerate(distribution) if abs(v-10)<1e-6]
    return dict(psi=psi,pivot='body_z' if np.all(pivot==0) else 'mount_z',H2=h2,
        gap_angle_deg=float(abs((psi-gap['center_deg']+180)%360-180)),com_xy_m=float(np.linalg.norm(com[:2])),
        com_z_m=float(com[2]),roll_plus_Nm=capacities[0],roll_minus_Nm=capacities[1],
        pitch_plus_Nm=capacities[2],pitch_minus_Nm=capacities[3],
        R_roll=asym(*capacities[:2]),R_pitch=asym(*capacities[2:]),
        yaw_torque_per_roll=float(abs(B[3]@distribution)/(B[1]@distribution)),
        tightest_upper_prop=names[tight],upper_utilization=float(distribution[tight]/10),
        upper_bound_hit='|'.join(upper_hit),lower_bound_hit='|'.join(lower),
        roll_plus_forces='|'.join('%.6f'%v for v in distribution),hover_forces='|'.join('%.6f'%v for v in hover))

rows=[candidate(float(psi),pivot) for pivot in (np.zeros(3),mount) for psi in range(0,360,5)]
with (OUT/'azimuth_scan.csv').open('w',newline='',encoding='utf-8-sig') as f:
    writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
baseline=candidate(current,np.zeros(3))
actual=[r for r in rows if r['pivot']=='mount_z' and r['H2']]
best=min(actual,key=lambda r:max(r['R_roll'],r['R_pitch']))
summary=dict(current=baseline,best_balanced_mount_candidate=best,
    current_H2=baseline['H2'],H2_angles=[r['psi'] for r in rows if r['pivot']=='body_z' and r['H2']],
    total_mass_kg=float(mass),base_link_mass_kg=float(m[d['body_names'].index('base_link')]),
    prop_mass_kg=float(sum(m[d['body_names'].index(n)] for n in names)),arm_mass_kg=float(m[arm].sum()),
    arm_com_m=((m[arm,None]*p[arm]).sum(0)/m[arm].sum()).tolist(),
    max_axis_asymmetry_relative_reduction=1-max(best['R_roll'],best['R_pitch'])/max(baseline['R_roll'],baseline['R_pitch']),
    dz_effect_on_vertical_force_torque='exactly zero: (r cross [0,0,F])=(ry*F,-rx*F,0)',
    asset_change=False)
centers=json.loads((OUT/'prop_levels_centers.json').read_text())
visual_xy=np.array([[next(p for p in centers['props'] if p['name']==name)[a] for a in ('x','y')] for name in names])
visual_rows=[candidate(float(psi),pivot,visual_xy) for pivot in (np.zeros(3),mount) for psi in range(0,360,5)]
with (OUT/'visual_geometry_sensitivity.csv').open('w',newline='',encoding='utf-8-sig') as f:
    writer=csv.DictWriter(f,fieldnames=list(visual_rows[0]));writer.writeheader();writer.writerows(visual_rows)
summary['visual_geometry_sensitivity_current']=candidate(current,np.zeros(3),visual_xy)
summary['visual_geometry_sensitivity_best']=min([r for r in visual_rows if r['pivot']=='mount_z' and r['H2']],key=lambda r:max(r['R_roll'],r['R_pitch']))
summary['visual_vs_actuation_xy_max_discrepancy_m']=float(abs(visual_xy-xy).max())
(OUT/'azimuth_summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
text=json.dumps(summary,ensure_ascii=False,indent=2)+'\n\n'+(OUT/'azimuth_scan.csv').read_text(encoding='utf-8-sig')
(OUT/'azimuth_analysis.log').write_text(text,encoding='utf-8')
print(json.dumps(summary,indent=2))
