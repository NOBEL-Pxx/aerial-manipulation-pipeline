"""Bounded slip feedback using simulated object/tool relative pose, not known mu.

This is a state-feedback prototype. A real deployment needs a tactile or visual
relative-motion estimator; PhysX object pose is explicitly a simulation oracle.
"""
import numpy as np


class SlipCompensator:
    def __init__(self, dt=1/60, base_force=1., max_force=2.5):
        self.dt=dt
        self.force=base_force
        self.max_force=max_force
        self.previous=None
        self.filtered_speed=0.
        self.downward_displacement=0.
        self.debounce=0
        self.events=0
        self.first_detection=None
        self.state='disarmed'
        self.missing_contact_frames=0
        self.ever_detected=False
        self.pause_until=-1.

    def update(self, relative_position, tool_rotation, forces, armed, t):
        relative_position=np.asarray(relative_position)
        if not armed:
            self.previous=None
            self.state='disarmed'
            return self.force
        if self.previous is None:
            self.previous=relative_position.copy()
            self.state='monitor'
            return self.force
        # Differencing in the moving tool frame removes rigid tool translation
        # and rotation. Project each relative increment onto world gravity.
        vertical_increment=float((tool_rotation@(relative_position-self.previous))[2])
        self.previous=relative_position.copy()
        self.downward_displacement-=vertical_increment
        speed=-vertical_increment/self.dt
        self.filtered_speed+=(1-np.exp(-self.dt/.03))*(speed-self.filtered_speed)
        bilateral=bool(np.min(forces)>.05)
        self.missing_contact_frames=0 if bilateral else self.missing_contact_frames+1
        if not bilateral:
            self.debounce=0
            self.state='contact_lost' if self.missing_contact_frames>=12 else 'contact_wait'
            return self.force  # Never chase a lost object by blind closure.
        suspect=self.filtered_speed>.0015
        self.debounce=self.debounce+1 if suspect else 0
        if self.debounce>=2:
            if not self.ever_detected:
                self.first_detection=dict(t=float(t),downward_displacement_mm=self.downward_displacement*1000,
                                          downward_velocity_mm_s=self.filtered_speed*1000)
            self.ever_detected=True
            self.pause_until=t+.35
            self.events+=1
            self.state='force_increase'
            self.force=min(self.max_force,self.force+4.*self.dt)
        elif self.ever_detected:
            self.state='force_latched'
        else:
            self.state='monitor'
        return self.force
