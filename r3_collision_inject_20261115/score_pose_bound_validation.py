import json
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parent.parent
OUT=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else ROOT/'results/pose_bound_validation_20261122'
def main():
    rows=[]
    for d in OUT.glob('entry*'):
        if not (d/'body_pose_frames.jsonl').exists() or not (d/'contact_probe.json').exists():continue
        pre=json.loads((d/'pose_prediction_before_brake.json').read_text())
        poses=[json.loads(x) for x in (d/'body_pose_frames.jsonl').read_text().splitlines()]
        post=[r for r in poses if pre['frame_before_step']<r['frame']<=pre['frame_before_step']+480]
        assert post[0]['frame']==pre['frame_before_step']+1
        angles=[];support=[]
        for r in post:
            i=r['body_names'].index('base_link');q=r['quaternions_xyzw'][i];R=Rotation.from_quat(q)
            angles.append(R.as_euler('xyz'));support.append(.25*np.abs(R.inv().apply(pre['normal'])).sum())
        angles=np.asarray(angles);limits=np.array(pre['pose_bound']['limits_rad'])
        yaw_diff=(angles[:,2]-pre['pose_bound']['initial_yaw']+np.pi)%(2*np.pi)-np.pi
        violation=(np.abs(angles[:,0])>limits[0])|(np.abs(angles[:,1])>limits[1])|(np.abs(yaw_diff)>limits[2])
        probe=json.loads((d/'contact_probe.json').read_text());clear=pre['conditional_predicts_no_contact']
        row=dict(case=d.name,predicted_support_bound_m=pre['pose_bound']['support_bound_m'],
            actual_max_support_m=float(max(support)),pose_box_violation_frames=int(violation.sum()),
            support_bound_violation=bool(max(support)>pre['pose_bound']['support_bound_m']+1e-8),
            predicts_no_contact=clear,contact_frames=probe['unique_contact_poll_frames'],
            dangerous_false_clear=bool(clear and probe['unique_contact_poll_frames']>0),
            conservative_rejection=bool(not clear and probe['unique_contact_poll_frames']==0),
            predicted_before_first_step=True,observed_horizon_steps=len(post))
        rows.append(row)
    (OUT/'score.json').write_text(json.dumps(rows,indent=2))
    (OUT/'metrics.json').write_text(json.dumps(dict(completed=len(rows),planned=8,
        dangerous_false_clear=sum(r['dangerous_false_clear'] for r in rows),
        conservative_rejections=sum(r['conservative_rejection'] for r in rows),
        pose_box_violating_episodes=sum(r['pose_box_violation_frames']>0 for r in rows)),indent=2))
    print(json.dumps(rows,indent=2))
if __name__=='__main__':main()
