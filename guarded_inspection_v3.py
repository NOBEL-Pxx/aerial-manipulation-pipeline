"""v2's two-tier rule with tier 1 replaced by an exact voxel supercover.

The evidence tier changes: the commanded segment is traversed cell by cell
(Amanatides-Woo) on the same rounded lattice the gate labels cells on, so a corner
cell that the 0.2 m sampling straddles is no longer skipped. Tier 2 is then the
+-radius dilation of those exact swept cells, which is what v2's envelope
approximated from the samples --- so v3 is the same two-tier claim evaluated on
exact cells instead of sampled ones, not a different rule.

Cell convention: v2 labels a cell by round(p / cell) * cell, i.e. cell k spans
[(k - .5) * cell, (k + .5) * cell]; the traversal uses that convention, not the
floor-cell convention, which is what makes it agree with the gate.
"""

import numpy as np


def _lattice_cells(position, endpoint, cell):
    """All cells the segment position->endpoint touches, in the gate's lattice."""
    a = np.asarray(position, dtype=float) / cell
    b = np.asarray(endpoint, dtype=float) / cell
    i = np.floor(a + .5).astype(int)
    d = b - a
    step = np.sign(d).astype(int)
    tmax = np.full(3, np.inf)
    tdelta = np.zeros(3)
    for k in range(3):
        if d[k] != 0:
            boundary = i[k] + .5 * step[k]
            tmax[k] = (boundary - a[k]) / d[k]
            tdelta[k] = 1. / abs(d[k])
    cells = {tuple(i)}
    for _ in range(4096):                      # bounded by lattice distances, not a real limit
        k = int(np.argmin(tmax))
        if tmax[k] > 1. + 1e-12:
            break
        i[k] += step[k]
        tmax[k] += tdelta[k]
        cells.add(tuple(i))
    return {tuple(float(ci) * cell for ci in c) for c in cells}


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
    corridor = _lattice_cells(position, endpoint, cell)
    envelope = {tuple(np.round((np.asarray(c) + offset) / cell) * cell)
                for c in corridor for offset in offsets}
    corridor_occupied = corridor & occupied
    envelope_occupied = envelope & occupied
    corridor_unknown = corridor - occupied - free
    unverified = sorted(envelope - occupied - free - corridor)
    sampled = {tuple(np.round(point / cell) * cell) for point in
               np.linspace(position, endpoint, max(2, int(horizon / .2) + 1))}
    verdict = ("blocked" if envelope_occupied
               else "undecidable" if corridor_unknown else "clear")
    return dict(verdict=verdict, rule="two_tier_v3_supercover",
                total=len(envelope), occupied=len(envelope_occupied),
                unknown=len(envelope - occupied - free),
                free=len(envelope & free - occupied),
                corridor_total=len(corridor),
                corridor_occupied=len(corridor_occupied),
                corridor_free=len(corridor & free - occupied),
                corridor_unknown=len(corridor_unknown),
                corridor_extra_cells=len(corridor - sampled),
                unverified=len(unverified),
                unverified_cells=unverified,
                horizon_m=horizon, braking_m=braking,
                radius_m=radius, speed_limit_m_s=speed_limit,
                assumed_deceleration_m_s2=deceleration,
                assumed_latency_s=latency,
                sample_cells=sorted(envelope))
