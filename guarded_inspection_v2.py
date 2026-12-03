"""Two-tier observed-space authorization for short, speed-limited inspection motion.

Tier 1 (evidence): every voxel the commanded segment itself passes through must
carry a free label. This is the swept corridor of the body centre.
Tier 2 (exclusion): no voxel anywhere inside the +-radius envelope may carry an
occupied label.

Unknown voxels that lie inside the envelope but outside the corridor are written
out as `unverified` and do **not** veto the step. This is a narrower claim than
v1, not a relabelling of unknown as free: the corridor must be evidenced free, and
no known obstacle may sit within the envelope.

This remains a sampled map check conditional on free-space labels. It is not a
continuous swept-volume safety certificate, and the unverified ring is exactly the
part of the envelope this rule does not certify.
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
    corridor = {tuple(np.round(point / cell) * cell) for point in centers}
    envelope = {tuple(np.round(point / cell) * cell)
                for point in (centers[:, None] + offsets).reshape(-1, 3)}
    corridor_occupied = corridor & occupied
    envelope_occupied = envelope & occupied
    corridor_unknown = corridor - occupied - free
    unverified = sorted(envelope - occupied - free - corridor)
    verdict = ("blocked" if envelope_occupied
               else "undecidable" if corridor_unknown else "clear")
    return dict(verdict=verdict, rule="two_tier_v2",
                total=len(envelope), occupied=len(envelope_occupied),
                unknown=len(envelope - occupied - free),
                free=len(envelope & free - occupied),
                corridor_total=len(corridor),
                corridor_occupied=len(corridor_occupied),
                corridor_free=len(corridor & free - occupied),
                corridor_unknown=len(corridor_unknown),
                unverified=len(unverified),
                unverified_cells=unverified,
                horizon_m=horizon, braking_m=braking,
                radius_m=radius, speed_limit_m_s=speed_limit,
                assumed_deceleration_m_s2=deceleration,
                assumed_latency_s=latency,
                sample_cells=sorted(envelope),
                corridor_cells=sorted(corridor),
                occupied_cells=sorted(envelope & occupied),
                free_cells=sorted(envelope & free - occupied))
