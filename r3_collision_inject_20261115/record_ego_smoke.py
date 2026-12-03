#!/usr/bin/env python3
import json,sys,time,math
import rospy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from traj_utils.msg import Bspline
rospy.init_node('isolated_baseline_recorder',anonymous=True)
out=sys.argv[1];positions=[];counts=dict(odom=0,command=0,bspline=0)
def odom(m):
    p=m.pose.pose.position;positions.append([time.monotonic(),p.x,p.y,p.z]);counts['odom']+=1
def cmd(m):counts['command']+=1
def traj(m):counts['bspline']+=1
rospy.Subscriber('/drone_0_visual_slam/odom',Odometry,odom,queue_size=100)
rospy.Subscriber('/drone_0_planning/pos_cmd',PositionCommand,cmd,queue_size=100)
rospy.Subscriber('/drone_0_planning/bspline',Bspline,traj,queue_size=100)
deadline=time.monotonic()+40
while not rospy.is_shutdown() and time.monotonic()<deadline:time.sleep(.1)
result=dict(counts=counts,positions=positions,
    simulator='upstream poscmd_2_odom ideal kinematic follower; not Isaac/PhysX',
    pipeline_smoke=all(v>0 for v in counts.values()))
if positions:
    result['x_range_m']=[min(p[1] for p in positions),max(p[1] for p in positions)]
    result['first_waypoint_min_distance_m']=min(math.sqrt((p[1]-15)**2+p[2]**2+(p[3]-1)**2) for p in positions)
with open(out,'w') as f:json.dump(result,f,indent=2)
print(json.dumps({k:v for k,v in result.items() if k!='positions'}))
