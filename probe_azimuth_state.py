"""Physical zero-pose body mass/CoM/inertia sampling; no geometry bounds."""
import json
from pathlib import Path
import numpy as np

def run(c):
    import __main__ as main
    r=c['follower'];channel=c['gripper_channel'];ids=c['follower_ids']
    opened,g=channel.opened,channel.g
    channel.opened=1.4;channel.g=1.
    target=np.zeros(6);target[5]=1.4
    for _ in range(480):c['physics_step'](c['source_sample'](target))
    R=main.rotation_matrix(r.data.root_quat_w.torch)[0].cpu().numpy()
    root=r.data.root_pos_w.torch[0].cpu().numpy()
    names=list(r.body_names)
    body=(r.data.body_pos_w.torch[0].cpu().numpy()-root)@R
    com=(r.data.body_com_pos_w.torch[0].cpu().numpy()-root)@R
    masses=r.data.body_mass.torch[0].cpu().numpy()
    inertia=r.data.body_inertia.torch[0].cpu().numpy().reshape(-1,3,3)
    orientations=main.rotation_matrix(r.data.body_com_quat_w.torch[0]).cpu().numpy()
    orientations=np.einsum('ij,njk->nik',R.T,orientations)
    arm=[i for i,n in enumerate(names) if n not in ['base_link','back_left_prop','back_right_prop','front_left_prop','front_right_prop']]
    shoulder=next((i for i,n in enumerate(names) if 'shoulder' in n),None)
    if shoulder is None:raise RuntimeError('resolve shoulder from body names '+str(names))
    vector=body[names.index('gripper')]-body[shoulder]
    report=dict(body_names=names,mass=masses.tolist(),body_pos=body.tolist(),com_pos=com.tolist(),
        inertia_local=inertia.tolist(),inertia_orientation=orientations.tolist(),arm_indices=arm,
        joint_names=list(main.JOINT_NAMES),joint_positions=r.data.joint_pos.torch[0,ids].cpu().numpy().tolist(),
        shoulder_name=names[shoulder],shoulder_to_gripper=vector.tolist(),
        operation_angle_deg=float(np.degrees(np.arctan2(vector[1],vector[0]))%360),
        com=(masses[:,None]*com).sum(0).tolist())
    report['com']=(np.asarray(report['com'])/masses.sum()).tolist()
    out=Path(main.__file__).parent/'results'/'azimuth';out.mkdir(exist_ok=True)
    (out/'physical_state.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    main.log('方位物理状态 '+json.dumps(report,ensure_ascii=False))
    channel.opened=opened;channel.g=g
