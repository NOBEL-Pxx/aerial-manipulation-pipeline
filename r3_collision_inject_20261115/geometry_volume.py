"""Exact segment-to-AABB geometry used by the volume audits.

The distance is the minimum of a convex piecewise-quadratic function.  Its
breakpoints are the parameters at which a coordinate crosses a box face.  On
each open interval the active box faces are fixed, so the stationary point is
available in closed form; checking every interval plus the endpoints gives the
global minimum without iterative search.
"""
from __future__ import annotations

import numpy as np


def segment_box_distance(p0, p1, lo, hi) -> float:
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    lo = np.asarray(lo, float)
    hi = np.asarray(hi, float)
    d = p1 - p0

    ts = [0.0, 1.0]
    for axis in range(3):
        if abs(d[axis]) < 1e-15:
            continue
        for bound in (lo[axis], hi[axis]):
            t = (bound - p0[axis]) / d[axis]
            if 0.0 < t < 1.0:
                ts.append(float(t))
    ts = sorted(set(ts))

    def point(t):
        return p0 + t * d

    def dist(t):
        q = point(t)
        e = np.maximum(np.maximum(lo - q, q - hi), 0.0)
        return float(np.sqrt(e @ e))

    best = min(dist(t) for t in ts)
    for a, b in zip(ts[:-1], ts[1:]):
        mid = 0.5 * (a + b)
        q = point(mid)
        active = []
        for axis in range(3):
            if q[axis] > hi[axis]:
                active.append((axis, hi[axis]))
            elif q[axis] < lo[axis]:
                active.append((axis, lo[axis]))
        if not active:
            best = 0.0
            continue
        denom = sum(d[axis] * d[axis] for axis, _ in active)
        if denom <= 1e-18:
            continue
        numer = sum((p0[axis] - bound) * d[axis] for axis, bound in active)
        t = -numer / denom
        if a <= t <= b and not any(abs(t - s) < 1e-14 for s in ts):
            best = min(best, dist(t))
    return best


def point_box_distance(p, lo, hi) -> float:
    p = np.asarray(p, float)
    e = np.maximum(np.maximum(np.asarray(lo, float) - p, p - np.asarray(hi, float)), 0.0)
    return float(np.sqrt(e @ e))


def segment_box_hits(p0, p1, lo, hi, radius, tol=1e-9) -> tuple[bool, float]:
    """Closed intersection: touching the surface counts as a hit."""
    distance = segment_box_distance(p0, p1, lo, hi)
    return distance <= radius + tol, distance
