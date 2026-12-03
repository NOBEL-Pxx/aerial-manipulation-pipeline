# -*- coding: utf-8 -*-
"""Normalized gripper input and actuator mapping (no Kit imports)."""
import numpy as np


class GripperChannel:
    def __init__(self, limits, closed=0.40, opened=1.40, calibrated=False):
        self.limits = np.asarray(limits, dtype=float)
        self.closed = float(closed)
        self.opened = float(opened)
        self.calibrated=calibrated
        if calibrated:
            self.closed,self.opened=-.1,.9
        self.q_knots=np.array([-.1,-.05,.05,.15,.25,.4,.65,.9])
        # Measured minimum gap over nine rays: y=-4/0/+4 mm,
        # insertion depths 70/72.5/75 mm. A finite contact patch avoids holes.
        self.width_knots=np.array([18.2810171,20.9075297,25.8216163,30.4486840,
                                   35.1326619,42.4905930,56.7993271,73.9701649])
        self.mid=float(np.interp(33.,self.width_knots,self.q_knots))
        if self.limits.shape != (2,) or self.limits[0] > self.closed or self.limits[1] < self.opened:
            raise ValueError('实测关节限位不能容纳当前夹爪标定端点')
        self.g = 1.0
        self.held = set()

    def angle(self, g):
        if self.calibrated:
            return float(np.clip(np.interp(g,[0.,.5,1.],[self.closed,self.mid,self.opened]),*self.limits))
        return float(np.clip(self.closed + np.clip(g, 0., 1.) * (self.opened-self.closed), *self.limits))

    def normalized(self, angle):
        if self.calibrated:
            return float(np.interp(angle,[self.closed,self.mid,self.opened],[0.,.5,1.]))
        return float(np.clip((angle-self.closed)/(self.opened-self.closed), 0., 1.))

    def keyboard_step(self):
        self.g = float(np.clip(self.g + .02 * (int(']' in self.held)-int('[' in self.held)), 0., 1.))
        return self.g

    def trigger(self, degrees):
        self.g = float(np.clip(degrees/25., 0., 1.))
        return self.g

    def estimated_mm(self, angle):
        if self.calibrated:
            return float(np.interp(angle,self.q_knots,self.width_knots))
        # Endpoint-based estimate only: the >=60mm endpoint is a lower bound,
        # not a metrology calibration. Never report this value as measured width.
        return 17. + 43. * self.normalized(angle)


if __name__ == '__main__':
    import sys
    import runpy
    from pathlib import Path
    if '--gripper-test' not in sys.argv:
        sys.argv.append('--gripper-test')
    runpy.run_path(str(Path(__file__).with_name('teleop_m1.py')), run_name='__main__')
