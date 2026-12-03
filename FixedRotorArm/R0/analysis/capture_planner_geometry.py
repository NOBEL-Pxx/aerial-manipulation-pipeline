#!/usr/bin/env python3
"""Capture planner-side geometry for Table I reconstruction.

Subscribes once to:
  /global_map                  (sensor_msgs/PointCloud2)
  /visualization/polyhedra1    (decomp_ros_msgs/PolyhedronArray)
  /visualization/path1         (visualization_msgs/Marker; LINE_STRIP)
  /trajectory, /trajectory_arm (quadrotor_msgs/PolynomialTrajectory)

Writes JSON/npy into OUTDIR. This is a read-only observer; it does not
change the planner or the task.
"""
import json
import os
import sys
import time

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from decomp_ros_msgs.msg import PolyhedronArray
from quadrotor_msgs.msg import PolynomialTrajectory
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker

OUTDIR = sys.argv[1] if len(sys.argv) > 1 else "/tmp/capture"
os.makedirs(OUTDIR, exist_ok=True)


def poly_to_dict(msg):
    out = []
    for poly in msg.polyhedrons:
        pts = [[p.x, p.y, p.z] for p in poly.points]
        nrm = [[p.x, p.y, p.z] for p in poly.normals]
        out.append({"points": pts, "normals": nrm})
    return out


class Capture:
    def __init__(self):
        self.polys = None
        self.path = None
        self.traj = None
        self.traj_arm = None
        rospy.Subscriber("/visualization/polyhedra1", PolyhedronArray, self.poly_cb, queue_size=1)
        rospy.Subscriber("/visualization/path1", Marker, self.path_cb, queue_size=1)
        rospy.Subscriber("/trajectory", PolynomialTrajectory, self.traj_cb, queue_size=1)
        rospy.Subscriber("/trajectory_arm", PolynomialTrajectory, self.arm_cb, queue_size=1)

    def poly_cb(self, msg):
        if self.polys is None:
            self.polys = poly_to_dict(msg)
            with open(os.path.join(OUTDIR, "polyhedra.json"), "w") as f:
                json.dump(self.polys, f)
            rospy.loginfo("captured %d polyhedra", len(self.polys))

    def path_cb(self, msg):
        if self.path is None:
            pts = [[p.x, p.y, p.z] for p in msg.points]
            self.path = pts
            with open(os.path.join(OUTDIR, "path.json"), "w") as f:
                json.dump(pts, f)
            rospy.loginfo("captured path with %d points", len(pts))

    def traj_cb(self, msg):
        if self.traj is None:
            self.traj = {
                "num_segment": msg.num_segment,
                "time": list(msg.time),
                "coef_x": list(msg.coef_x),
                "coef_y": list(msg.coef_y),
                "coef_z": list(msg.coef_z),
                "order": list(msg.order),
            }
            with open(os.path.join(OUTDIR, "trajectory.json"), "w") as f:
                json.dump(self.traj, f)

    def arm_cb(self, msg):
        if self.traj_arm is None:
            self.traj_arm = {
                "num_segment": msg.num_segment,
                "time": list(msg.time),
                "coef_x": list(msg.coef_x),
                "coef_y": list(msg.coef_y),
                "coef_z": list(msg.coef_z),
                "order": list(msg.order),
            }
            with open(os.path.join(OUTDIR, "trajectory_arm.json"), "w") as f:
                json.dump(self.traj_arm, f)


def map_main():
    """Typed point-cloud capture, separate node so AnyMsg decoding is avoided."""
    rospy.init_node("r0_capture_map", anonymous=True)
    path = os.path.join(OUTDIR, "map.npy")

    def cb(msg):
        if os.path.exists(path):
            return
        pts = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)), dtype=np.float64)
        np.save(path, pts)
        rospy.loginfo("captured map with %d points", len(pts))

    rospy.Subscriber("/global_map", PointCloud2, cb, queue_size=1)
    rospy.spin()


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[2] == "map":
        map_main()
    else:
        rospy.init_node("r0_capture_planner", anonymous=True)
        c = Capture()
        rospy.spin()
