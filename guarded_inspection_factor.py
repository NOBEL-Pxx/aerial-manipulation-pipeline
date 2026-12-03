"""The two-tier rule with its two discretisation choices taken apart.

v2 and v3 differ in how the corridor is enumerated (0.2 m samples vs a cell-by-cell
walk) and both round the exclusion ring outward onto the lattice, which at
radius 0.55 m and cell 0.75 m turns +-0.55 m into +-1 cell per axis. A comparison
that changes both at once cannot say which one moved the flight, so this module
takes the two choices as separate inputs and evaluates the same claim under all
four combinations:

    corridor = 'sample' | 'walk'      how the cells the body centre crosses are found
    ring     = 'impl'   | 'doc'       +-radius rounded to cells ('impl', what the
                                      code does) or the thickened segment itself
                                      ('doc', what the docstring says)

Semantics are unchanged: a known-occupied cell inside the ring blocks the step; an
unknown cell inside the corridor (and not in the ring) makes it undecidable; else
clear. Unknown cells in the ring are logged unverified and do not veto, as in v2.
"""

import numpy as np

from guarded_inspection_v3 import _lattice_cells
from guarded_inspection_v4 import _cells


def _sample_cells(position, endpoint, cell, step=.2):
    """The cells v2's samples land in, in the gate's lattice."""
    span = float(np.linalg.norm(np.asarray(endpoint, dtype=float) - position))
    points = np.linspace(position, endpoint, max(2, int(span / step) + 1))
    return {tuple(np.round(p / cell) * cell) for p in points}


def guarded_motion_evidence(position, target, velocity, occupied, free,
                            cell=.75, radius=.55, speed_limit=.5,
                            latency=.4, deceleration=1.5,
                            corridor='walk', ring='impl'):
    position = np.asarray(position, dtype=float)
    delta = np.asarray(target, dtype=float) - position
    distance = float(np.linalg.norm(delta))
    speed = max(float(np.linalg.norm(velocity)), speed_limit)
    braking = speed * latency + speed * speed / (2 * deceleration)
    horizon = min(distance, .6 + braking)
    endpoint = position + delta * (horizon / max(distance, 1e-9))

    if corridor == 'walk':
        cells = _lattice_cells(position, endpoint, cell)
    elif corridor == 'sample':
        cells = _sample_cells(position, endpoint, cell)
    else:
        raise ValueError('corridor must be walk or sample')

    if ring == 'impl':
        offsets = np.array([(x, y, z) for x in (-radius, 0., radius)
                            for y in (-radius, 0., radius)
                            for z in (-radius, 0., radius)])
        envelope = {tuple(np.round((np.asarray(c) + offset) / cell) * cell)
                    for c in cells for offset in offsets}
    elif ring == 'doc':
        # The ring the docstring describes: the segment thickened by the radius,
        # intersected with the lattice, no rounding of the dilation itself.
        envelope = _cells(position, endpoint, radius, cell)
    else:
        raise ValueError('ring must be impl or doc')

    corridor_occupied = cells & occupied
    envelope_occupied = envelope & occupied
    corridor_unknown = cells - occupied - free
    unverified = sorted(envelope - occupied - free - cells)
    verdict = ("blocked" if envelope_occupied
               else "undecidable" if corridor_unknown else "clear")
    return dict(verdict=verdict, rule=f"two_tier_{corridor}_{ring}",
                total=len(envelope), occupied=len(envelope_occupied),
                unknown=len(envelope - occupied - free),
                free=len(envelope & free - occupied),
                corridor_total=len(cells),
                corridor_occupied=len(corridor_occupied),
                corridor_free=len(cells & free - occupied),
                corridor_unknown=len(corridor_unknown),
                unverified=len(unverified),
                unverified_cells=unverified,
                horizon_m=horizon, braking_m=braking,
                radius_m=radius, speed_limit_m_s=speed_limit,
                assumed_deceleration_m_s2=deceleration,
                assumed_latency_s=latency,
                sample_cells=sorted(envelope))
