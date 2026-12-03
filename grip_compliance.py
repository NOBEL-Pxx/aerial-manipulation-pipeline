"""Force-feedback admittance outside a torque-limited soft joint drive."""
import numpy as np


class GripCompliance:
    def __init__(self, limits, dt=1/60, target_force=1.0, max_deflection=.04):
        self.limits=np.asarray(limits,dtype=float)
        self.dt=dt
        self.target_force=target_force  # N per jaw; calibrated only on test load
        self.max_deflection=max_deflection
        self.enabled=False
        self.target=None
        self.filtered=np.zeros(2)
        self.raw=np.zeros(2)
        self.state='position'
        self.opening=False

    def update(self, requested, actual, forces):
        self.raw=np.asarray(forces,dtype=float)
        self.filtered += (1-np.exp(-self.dt/.04))*(self.raw-self.filtered)
        if not self.enabled:
            self.target=float(requested)
            return self.target
        if self.target is None:
            self.target=float(actual)
        # Opening always has priority over autonomous force regulation.
        if requested>actual+.08:
            self.opening=True
        elif requested<actual-.08:
            self.opening=False
        if self.opening:
            self.state='opening'
            velocity=float(np.clip(6.*(requested-actual),-.3,.3))
        elif self.raw.max()>4.:
            self.state='overload_release'
            velocity=.3
        elif self.filtered[1]>.03:
            self.state='force_hold'
            velocity=float(np.clip(.12*(self.filtered.mean()-self.target_force),-.08,.12))
        else:
            self.state='contact_search'
            velocity=-.12
        self.target += velocity*self.dt
        # Bound elastic deflection rather than integrating against contact.
        self.target=float(np.clip(self.target,actual-self.max_deflection,actual+self.max_deflection))
        self.target=float(np.clip(self.target,*self.limits))
        return self.target
