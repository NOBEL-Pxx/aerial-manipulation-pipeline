#!/usr/bin/env python3
"""Isolated ROS1 / UDP adapter. Actual Isaac odometry, never poscmd_2_odom."""
import argparse,json,socket,threading,time
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from rosgraph_msgs.msg import Clock
from quadrotor_msgs.msg import PositionCommand
from traj_utils.msg import Bspline

ap=argparse.ArgumentParser();ap.add_argument('--port',type=int,default=11541)
args=ap.parse_args();rospy.init_node('isaac_udp_adapter')
odom=rospy.Publisher('/drone_0_visual_slam/odom',Odometry,queue_size=2)
cloud=rospy.Publisher('/drone_0_sensor/cloud',PointCloud2,queue_size=1)
clock=rospy.Publisher('/clock',Clock,queue_size=2)
goal=rospy.Publisher('/move_base_simple/goal',PoseStamped,queue_size=1)
lock=threading.Lock();state=dict(command=None,epoch=-1,required_id=None,plans=0,commands=0,last_goal_t=-1e9,goal_t=-1e9)
def trajectory(m):
    with lock:
        if m.start_time.to_sec()<state['goal_t']-.001:return
        state['plans']+=1;state['required_id']=m.traj_id
def command(m):
    with lock:
        state['commands']+=1
        if state['required_id'] is None or m.trajectory_id!=state['required_id']:return
        state['command']=dict(t=m.header.stamp.to_sec(),p=[m.position.x,m.position.y,m.position.z],
            v=[m.velocity.x,m.velocity.y,m.velocity.z],a=[m.acceleration.x,m.acceleration.y,m.acceleration.z],
            yaw=m.yaw,yaw_rate=m.yaw_dot,trajectory_id=m.trajectory_id,epoch=state['epoch'])
rospy.Subscriber('/drone_0_planning/bspline',Bspline,trajectory,queue_size=5)
rospy.Subscriber('/drone_0_planning/pos_cmd',PositionCommand,command,queue_size=5)
sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.bind(('0.0.0.0',args.port));sock.settimeout(1)
print('READY UDP %d'%args.port,flush=True)
while not rospy.is_shutdown():
    try:packet,addr=sock.recvfrom(65500)
    except socket.timeout:continue
    try:
        d=json.loads(packet);stamp=rospy.Time.from_sec(d['t']);clock.publish(Clock(clock=stamp))
        m=Odometry();m.header.stamp=stamp;m.header.frame_id='world';m.child_frame_id='base_link'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=d['p']
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=d['q_xyzw']
        m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z=d['v'];odom.publish(m)
        if 'cloud' in d:
            cloud.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp,frame_id='world'),d['cloud']))
        with lock:
            new=d.get('goal_epoch',-1)!=state['epoch']
            if new:state.update(epoch=d['goal_epoch'],command=None,required_id=None,last_goal_t=-1e9,goal_t=d['t'])
            send_goal=d.get('planning_enabled',True) and state['required_id'] is None and d['t']-state['last_goal_t']>.5
            if send_goal:state['last_goal_t']=d['t']
        if send_goal:
            # Flight type 1 upstream callback currently fixes z=1; the isolated
            # integration patch restores the message's requested altitude.
            g=PoseStamped();g.header.stamp=stamp;g.header.frame_id='world'
            g.pose.position.x,g.pose.position.y,g.pose.position.z=d['goal'];g.pose.orientation.w=1
            goal.publish(g);print('GOAL',state['epoch'],d['goal'],flush=True)
        with lock:reply=dict(seq=d['seq'],command=state['command'],plans=state['plans'],commands=state['commands'],epoch=state['epoch'])
        sock.sendto(json.dumps(reply).encode(),addr)
    except Exception as e:print('PACKET ERROR',repr(e),flush=True)
