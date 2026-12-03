# -*- coding: utf-8 -*-
"""Episode recorder; run this file to launch the M1 collection workbench."""
from pathlib import Path
from datetime import datetime
import numpy as np


class EpisodeRecorder:
    def __init__(self, root, logger):
        self.root = Path(root) / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.log = logger
        self.rows = []
        self.active = False
        self.episode = 0
        self.last_path = None

    def start(self):
        if self.active:
            return
        self.rows = []
        self.active = True
        self.log('采集开始：时间轴和帧缓冲清零（不瞬移正在悬停的机器人）')

    def discard(self):
        self.rows = []
        self.active = False
        self.log('已丢弃本次未保存采集')

    def record(self, robot, ids, leader_q, target, euler, com, velocity_command):
        if not self.active:
            return
        def array(value):
            return value.detach().cpu().numpy().astype(np.float32).copy()
        q = array(robot.data.joint_pos.torch[:, ids])
        self.rows.append(dict(
            obs_pos=array(robot.data.root_pos_w.torch),
            obs_quat=array(robot.data.root_quat_w.torch),
            obs_linvel=array(robot.data.root_lin_vel_w.torch),
            obs_angvel=array(robot.data.root_ang_vel_w.torch),
            obs_armq=q,
            obs_armdq=array(robot.data.joint_vel.torch[:, ids]),
            obs_com=np.asarray(com, dtype=np.float32).reshape(1, 3),
            act_vel=np.asarray(velocity_command, dtype=np.float32).reshape(1, 2),
            act_arm=np.asarray(target, dtype=np.float32).reshape(1, 6),
            timestamp=np.float64(len(self.rows) / 60.0),
            leader_q=np.asarray(leader_q, dtype=np.float32).copy(),
            follower_q=q[0].copy(),
            tracking_error=q[0] - np.r_[leader_q[:5], target[5]],
            attitude=np.asarray(euler, dtype=np.float32).copy(),
        ))

    def stop(self):
        self.active = False
        if not self.rows:
            self.log('采集为空：未保存文件')
            return None
        data = {key: np.stack([row[key] for row in self.rows]) for key in self.rows[0]}
        if not all(np.isfinite(value).all() for value in data.values()):
            raise ValueError('采集包含 NaN/Inf，拒绝保存')
        self.root.mkdir(parents=True, exist_ok=True)
        self.episode += 1
        self.last_path = self.root / f'ep_{self.episode:04d}.npz'
        np.savez(self.last_path, **data, meta=np.array([60.0], dtype=np.float32))
        self.log(f'采集已保存：{self.last_path} 帧数={len(self.rows)} 观测=28D 动作=8D')
        self.rows = []
        return self.last_path


if __name__ == '__main__':
    import runpy
    runpy.run_path(str(Path(__file__).with_name('teleop_m1.py')), run_name='__main__')
