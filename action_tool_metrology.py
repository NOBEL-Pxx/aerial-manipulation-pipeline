"""Measure the existing 30 mm task point from the PhysX gripper-link pose."""
import numpy as np
from gripper_metrology import FingerMetrology,rotation
class ToolPoint:
    def __init__(self,c):
        self.robot=c['follower'];self.body=list(self.robot.body_names).index('gripper')
        geometry=FingerMetrology(c['simulation'].stage,'/World/envs/env_0/Follower')
        inner=float(geometry.intersections(geometry.geometry['gripper'],.08).max())
        self.local=np.array([inner+.03/2+.005,0.,-.08])
    def read(self):
        robot=self.robot
        p=robot.data.body_pos_w.torch[0,self.body].numpy()
        R=rotation(robot.data.body_quat_w.torch[0,self.body].numpy())
        return p+R@self.local
