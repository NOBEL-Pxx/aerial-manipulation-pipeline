"""Observed-space authorization for short, speed-limited inspection motion.

This sampled map check is conditional on free-space labels and the assumed
deceleration. It is not a continuous swept-volume safety certificate.
"""

import numpy as np


def guarded_motion_evidence(position, target, velocity, occupied, free,
                            cell=.75, radius=.55, speed_limit=.5,
                            latency=.4, deceleration=1.5):
    position = np.asarray(position, dtype=float)
    delta = np.asarray(target, dtype=float) - position
    distance = float(np.linalg.norm(delta))
    speed = max(float(np.linalg.norm(velocity)), speed_limit)
    braking = speed * latency + speed * speed / (2 * deceleration)
    horizon = min(distance, .6 + braking)
    endpoint = position + delta * (horizon / max(distance, 1e-9))
    offsets = np.array([(x, y, z) for x in (-radius, 0., radius)
                        for y in (-radius, 0., radius)
                        for z in (-radius, 0., radius)])
    centers = np.linspace(position, endpoint, max(2, int(horizon / .2) + 1))
    cells = {tuple(np.round(point / cell) * cell)
             for point in (centers[:, None] + offsets).reshape(-1, 3)}
    blocked = len(cells & occupied)
    unknown = len(cells - occupied - free)
    verdict = "blocked" if blocked else "undecidable" if unknown else "clear"
    return dict(verdict=verdict, total=len(cells), occupied=blocked,
                unknown=unknown, free=len(cells & free - occupied),
                horizon_m=horizon, braking_m=braking,
                radius_m=radius, speed_limit_m_s=speed_limit,
                assumed_deceleration_m_s2=deceleration,
                assumed_latency_s=latency, sample_cells=sorted(cells),
                occupied_cells=sorted(cells & occupied),
                free_cells=sorted(cells & free - occupied))
