"""Generate isolated launch using official parameters; no ideal simulator."""
from pathlib import Path
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parent.parent
source=ROOT/'external/ego_planner_swarm_20261203/src/planner/plan_manage/launch/advanced_param.xml'
tree=E.parse(source);root=tree.getroot()
values=dict(map_size_x_='30',map_size_y_='30',map_size_z_='8',odometry_topic='visual_slam/odom',
    camera_pose_topic='sensor/pose',depth_topic='sensor/depth',cloud_topic='sensor/cloud',
    cx='160',cy='120',fx='240',fy='240',max_vel='.35',max_acc='.35',planning_horizon='4',
    point_num='1',flight_type='1',use_distinctive_trajs='true',obj_num_set='0',drone_id='0')
for i in range(5):
    for axis in 'xyz':values[f'point{i}_{axis}']='1.3' if axis=='z' else '0'
for a in root.findall('arg'):a.set('default',values[a.get('name')])
node=root.find('node')
overrides={'grid_map/obstacles_inflation':'.55','grid_map/virtual_ceil_height':'3.0',
    'grid_map/visualization_truncate_height':'8','optimization/dist0':'.4',
    'fsm/thresh_replan_time':'.7','fsm/thresh_no_replan_meter':'.4'}
for p in node.findall('param'):
    if p.get('name') in overrides:p.set('value',overrides.pop(p.get('name')))
assert not overrides,overrides
E.SubElement(node,'param',name='grid_map/isaac_virtual_floor',value='1.1',type='double')
E.SubElement(node,'param',name='isaac/reset_on_goal',value='true',type='bool')
E.SubElement(root,'param',name='use_sim_time',value='true')
srv=E.SubElement(root,'node',pkg='ego_planner',type='traj_server',name='isaac_traj_server',output='screen')
E.SubElement(srv,'remap',{'from':'position_cmd','to':'/drone_0_planning/pos_cmd'})
E.SubElement(srv,'remap',{'from':'~planning/bspline','to':'/drone_0_planning/bspline'})
E.SubElement(srv,'param',name='traj_server/time_forward',value='.5',type='double')
path=ROOT/'r3_collision_inject_20261115/ego_isaac.launch'
E.indent(tree);tree.write(path,encoding='utf-8',xml_declaration=True)
print(path)
