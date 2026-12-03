"""Compiled exact segment-to-AABB geometry for the live gate.

The r32 audit called a NumPy scalar routine once per candidate cube.  That is
adequate offline and too slow in the control loop.  This module keeps the same
closed predicate---the minimum of the convex piecewise-quadratic distance over
the segment's face crossings and its interior stationary points---and moves the
inner loop into a compiled kernel.  The Python layer only enumerates the
candidate lattice cells and looks their labels up in the certificate sets.
"""
from __future__ import annotations

import math

import numpy as np
from numba import njit

CELL = 0.75
HALF = CELL / 2.0


@njit(cache=True, fastmath=True)
def _coord(p, axis):
    if axis == 0:
        return p[0]
    if axis == 1:
        return p[1]
    return p[2]


@njit(cache=True, fastmath=True)
def _dist_at(p0, d, t, lo, hi):
    qx = p0[0] + t * d[0]
    qy = p0[1] + t * d[1]
    qz = p0[2] + t * d[2]
    ex = max(max(lo[0] - qx, qx - hi[0]), 0.0)
    ey = max(max(lo[1] - qy, qy - hi[1]), 0.0)
    ez = max(max(lo[2] - qz, qz - hi[2]), 0.0)
    return math.sqrt(ex * ex + ey * ey + ez * ez)


@njit(cache=True, fastmath=True)
def segment_box_distance(p0, p1, lo, hi):
    """Exact minimum distance from a closed segment to a closed AABB."""
    d0 = p1[0] - p0[0]
    d1 = p1[1] - p0[1]
    d2 = p1[2] - p0[2]

    ts = np.empty(9, np.float64)
    n = 2
    ts[0] = 0.0
    ts[1] = 1.0
    for axis in range(3):
        if axis == 0:
            dd = d0
        elif axis == 1:
            dd = d1
        else:
            dd = d2
        if abs(dd) > 1e-15:
            for bound in (lo[axis], hi[axis]):
                t = (bound - _coord(p0, axis)) / dd
                if 0.0 < t < 1.0:
                    ts[n] = t
                    n += 1
    for i in range(1, n):
        key = ts[i]
        j = i - 1
        while j >= 0 and ts[j] > key:
            ts[j + 1] = ts[j]
            j -= 1
        ts[j + 1] = key

    best = 1e300
    for i in range(n):
        val = _dist_at(p0, np.array([d0, d1, d2]), ts[i], lo, hi)
        if val < best:
            best = val

    for i in range(n - 1):
        a = ts[i]
        b = ts[i + 1]
        mid = 0.5 * (a + b)
        qx = p0[0] + mid * d0
        qy = p0[1] + mid * d1
        qz = p0[2] + mid * d2
        denom = 0.0
        numer = 0.0
        if qx > hi[0]:
            denom += d0 * d0
            numer += (p0[0] - hi[0]) * d0
        elif qx < lo[0]:
            denom += d0 * d0
            numer += (p0[0] - lo[0]) * d0
        if qy > hi[1]:
            denom += d1 * d1
            numer += (p0[1] - hi[1]) * d1
        elif qy < lo[1]:
            denom += d1 * d1
            numer += (p0[1] - lo[1]) * d1
        if qz > hi[2]:
            denom += d2 * d2
            numer += (p0[2] - hi[2]) * d2
        elif qz < lo[2]:
            denom += d2 * d2
            numer += (p0[2] - lo[2]) * d2
        if denom <= 1e-18:
            continue
        t = -numer / denom
        if a <= t <= b:
            same = False
            for j in range(n):
                if abs(t - ts[j]) < 1e-14:
                    same = True
            if not same:
                val = _dist_at(p0, np.array([d0, d1, d2]), t, lo, hi)
                if val < best:
                    best = val
    return best


@njit(cache=True, fastmath=True)
def polyline_box_distance(points, lo, hi):
    """Minimum distance from a polyline (station samples) to one AABB."""
    best = 1e300
    for i in range(points.shape[0] - 1):
        d = segment_box_distance(points[i], points[i + 1], lo, hi)
        if d < best:
            best = d
    return best


@njit(cache=True, fastmath=True)
def point_box_distance(p, lo, hi):
    ex = max(max(lo[0] - p[0], p[0] - hi[0]), 0.0)
    ey = max(max(lo[1] - p[1], p[1] - hi[1]), 0.0)
    ez = max(max(lo[2] - p[2], p[2] - hi[2]), 0.0)
    return math.sqrt(ex * ex + ey * ey + ez * ez)


def candidate_centres(points, radius, cell=CELL):
    """Lattice cell centres whose closed cube can meet the radius envelope."""
    points = np.asarray(points, float)
    lo = points.min(axis=0) - radius - cell / 2.0
    hi = points.max(axis=0) + radius + cell / 2.0
    k0 = np.ceil(lo / cell - 1e-12).astype(np.int64)
    k1 = np.floor(hi / cell + 1e-12).astype(np.int64)
    ii, jj, kk = np.meshgrid(np.arange(k0[0], k1[0] + 1),
                             np.arange(k0[1], k1[1] + 1),
                             np.arange(k0[2], k1[2] + 1), indexing='ij')
    return np.stack([ii.ravel(), jj.ravel(), kk.ravel()], axis=1)


def capsule_hits(points, radius, free, occupied, cell=CELL, tol=1e-9):
    """Exact capsule containment against a cell-labelled certificate.

    ``points`` is the sampled polyline; the capsule is its radius offset.  A
    cell is a failure when its closed cube comes within ``radius`` of any
    segment and its label is not free.  Returns counts plus the first station
    index at which a non-free cube is met.
    """
    centres = candidate_centres(points, radius, cell)
    if centres.size == 0:
        return dict(unknown=0, occupied=0, cells=0, first_station=None,
                    min_distance_m=None)
    pts = np.asarray(points, float)
    n_unknown = n_occupied = 0
    first = None
    best = 1e300
    half = cell / 2.0
    for c in centres:
        key = (float(c[0] * cell), float(c[1] * cell), float(c[2] * cell))
        if key in free and key not in occupied:
            continue
        d = polyline_box_distance(pts, c * cell - half, c * cell + half)
        if d <= radius + tol:
            if key in occupied:
                n_occupied += 1
            else:
                n_unknown += 1
            if first is None:
                for i in range(pts.shape[0] - 1):
                    if segment_box_distance(pts[i], pts[i + 1],
                                            c * cell - half, c * cell + half) <= radius + tol:
                        first = i
                        break
        if d < best:
            best = d
    return dict(unknown=n_unknown, occupied=n_occupied, cells=int(centres.shape[0]),
                first_station=first,
                min_distance_m=None if best >= 1e299 else float(best))
