import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'results/contact_envelope_diag_v2_20261122'
d=OUT/'entry587_v0.70_d0.675'
g=json.loads((d/'collider_geometry.json').read_text())
path=next(p for p in g if 'Follower' in p);vertices=np.array(g[path]['points_in_actor'])
poses={r['frame']:r for r in map(json.loads,(d/'body_pose_frames.jsonl').read_text().splitlines())}
global_rows=[json.loads(x) for x in (d/'global_frames.jsonl').read_text().splitlines()]
events=[json.loads(x) for x in (d/'contact_pairs.jsonl').read_text().splitlines()]
probe=json.loads((d/'contact_probe.json').read_text());pre=json.loads((d/'prediction_before_brake.json').read_text())
lo,hi=np.array(pre['box']);values=[]
for row in global_rows:
    if row['frame']<=pre['frame_before_step']:continue
    pose=poses[row['frame']];index=pose['body_names'].index('base_link')
    pos=np.array(pose['positions'][index]);wxyz=np.array(pose['quaternions_wxyz'][index])
    # Legacy logger field is misnamed: Isaac Lab 3 returns xyzw.
    rotation=Rotation.from_quat(wxyz)
    world=rotation.apply(vertices)+pos
    support=float(pos[1]-world[:,1].min())
    gap=float(pos[1]-hi[1]);signed=float(world[:,1].min()-hi[1])
    values.append(dict(frame=row['frame'],support_m=support,center_gap_m=gap,
        source_cube_plane_gap_m=signed,euler_xyz_deg=rotation.as_euler('xyz',degrees=True).tolist()))
by_frame={v['frame']:v for v in values}
contacts=[(r,c) for r in events for c in r['contacts'] if np.linalg.norm(c['impulse'])>1e-10]
first_impulse=contacts[0][0]['frame']
max_support=max(v['support_m'] for v in values)
combined=pre['prediction']['corrected_forward_bound_m']+max_support
result=dict(collider=path,source_box_size_m=(vertices.max(axis=0)-vertices.min(axis=0)).tolist(),
    sensor_first_contact=by_frame[probe['first_contact_frame']],first_nonzero_reported_impulse=by_frame[first_impulse],
    min_source_cube_gap=min(values,key=lambda x:x['source_cube_plane_gap_m']),
    maximum_observed_support_m=max_support,
    combined_stopping_bound_plus_observed_support_m=combined,initial_gap_m=pre['prediction']['initial_gap_m'],
    combined_remaining_margin_m=pre['prediction']['initial_gap_m']-combined,
    combination_is_retrospective=True,
    warning='maximum support uses post-brake measured attitude; not available to frozen prospective predictor')
(OUT/'envelope_analysis.json').write_text(json.dumps(result,indent=2))
(OUT/'pose_support_frames.json').write_text(json.dumps(values))
print(json.dumps(result,indent=2))
