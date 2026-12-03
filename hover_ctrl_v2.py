"""Critically damped vertical acceleration feedback, retaining mass/CoM feedforward."""
import numpy as np


def collective_force(mass, error, velocity, integral, reference_velocity=0.0):
    # A single replacement of the underdamped vertical feedback law.
    # Integral force gain remains the existing 1.5; no dead zone is introduced.
    # Braking-distance governor prevents the acceleration clamp from destroying
    # critical damping on large steps. Near the target: kp=144,kd=24 (zeta=1).
    desired_speed=np.sign(error)*min(6.*abs(error),.7*np.sqrt(4.*abs(error)))
    acceleration = float(np.clip(24.*(reference_velocity+desired_speed-velocity), -2.0, 2.0))
    return mass*(9.81+acceleration) + 1.5*integral
