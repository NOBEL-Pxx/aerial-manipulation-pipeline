"""A second safety gate, written independently of v2 and v3.

Same claim, different arithmetic. v3 walks the segment cell by cell (Amanatides-Woo)
and dilates with a set of 27 offset points; this rule never takes a step and never
enumerates offsets. It asks a closed-form question instead: for each candidate cell
in the axis-aligned box around the swept segment, does the segment (or the segment
dilated by the body radius, for the envelope tier) intersect the cell's closed
volume? The answer comes from Liang-Barsky slab clipping over the three axes.

That makes this the check v3 cannot make for itself: two implementations that agree
on 1,084 recorded queries agree on the arithmetic, and where they disagree the
disagreement is a property of the discretisation, not of the map.

The horizon, braking distance and body radius are policy inputs shared with v3 on
purpose --- a blind audit must differ in the computation, not in the question.
"""

import numpy as np

_EPS = 1e-12


def _hits(position, delta, lo, hi):
    """Vectorised slab clip: which boxes [lo, hi] does p0 + t*delta, t in [0, 1], touch?"""
    t0 = np.zeros(lo.shape[0])
    t1 = np.ones(lo.shape[0])
    alive = np.ones(lo.shape[0], dtype=bool)
    for axis in range(3):
        d = delta[axis]
        if abs(d) < 1e-9:
            alive &= (position[axis] >= lo[:, axis]) & (position[axis] <= hi[:, axis])
            continue
        ta = (lo[:, axis] - position[axis]) / d
        tb = (hi[:, axis] - position[axis]) / d
        low = np.minimum(ta, tb)
        high = np.maximum(ta, tb)
        t0 = np.maximum(t0, low)
        t1 = np.minimum(t1, high)
        alive &= t0 <= t1
    return alive & (t1 >= 0.) & (t0 <= 1.) & (t0 <= t1)


def _cells(position, endpoint, pad, cell):
    """Cells whose closed volume, grown by pad on each axis, the segment touches."""
    p = np.asarray(position, dtype=float)
    q = np.asarray(endpoint, dtype=float)
    d = q - p
    lo_i = np.floor((np.minimum(p, q) - pad) / cell - .5).astype(int)
    hi_i = np.ceil((np.maximum(p, q) + pad) / cell + .5).astype(int)
    axes = [np.arange(lo_i[a], hi_i[a] + 1) for a in range(3)]
    grid = np.stack(np.meshgrid(*axes, indexing='ij'), -1).reshape(-1, 3)
    centres = grid.astype(float) * cell
    half = .5 * cell + pad
    hit = _hits(p, d, centres - half, centres + half)
    return {tuple(np.round(centres[i] / cell) * cell) for i in np.flatnonzero(hit)}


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
    corridor = _cells(position, endpoint, 0., cell)
    envelope = _cells(position, endpoint, radius, cell)
    corridor_occupied = corridor & occupied
    envelope_occupied = envelope & occupied
    corridor_unknown = corridor - occupied - free
    unverified = sorted(envelope - occupied - free - corridor)
    verdict = ("blocked" if envelope_occupied
               else "undecidable" if corridor_unknown else "clear")
    return dict(verdict=verdict, rule="two_tier_v4_slabclip",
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
                sample_cells=sorted(envelope))
