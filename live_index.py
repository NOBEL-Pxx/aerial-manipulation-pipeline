"""Incremental cell index carried inside the flight loop.

The audit layer rebuilt a cell set per certificate and timed that replay
(0.42 ms average, 5.09 ms worst frame). This module keeps the same lattice as a
live index that is synchronised from the map delta every frame and answers the
gate's stop query in place, so its cost can be measured where the deadline
actually applies: the 60 Hz control loop, not a post-hoc replay.

The index decides nothing on its own. It returns a verdict and the numbers the
caller writes into the evidence stream; the caller keeps the permit logic.

Cell convention matches the map: cells are multiples of 0.75 m, and the body
envelope is sampled as the 3x3x3 block of cells around each sweep station with
reach = ceil(radius / cell), i.e. one cell per axis at the inscribed radius
0.433 m. That is the conservative reading of the same lattice the audit used.
"""

import time
import os

import numpy as np

CELL = .75


def _exact_enabled():
    return os.environ.get('WM_EXACT_VOLUME', '0') == '1'


def _exact_module():
    try:
        from exact_geometry import capsule_hits
    except ImportError:
        import sys
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from exact_geometry import capsule_hits
    return capsule_hits



def cube_offsets(reach):
    """Integer cell offsets inside a cube of half-width `reach` cells."""
    r = int(np.ceil(reach))
    return [(i, j, k)
            for i in range(-r, r + 1)
            for j in range(-r, r + 1)
            for k in range(-r, r + 1)]


class CellIndex:
    def __init__(self, cell=CELL):
        self.cell = float(cell)
        self.free = set()
        self.occupied = set()
        self.frames = 0
        self.delta_cells = []
        self.t_update_ms = []
        self.t_query_ms = []
        if os.environ.get('WM_EXACT_VOLUME', '0') == '1':
            # Compile the exact kernel during startup, not on the first
            # safety-critical query.  The warm-up is outside the control loop.
            try:
                _exact_module()(np.array([[0., 0., 0.], [0., .1, 0.]]),
                                .4330, set(), set())
            except Exception:
                pass

    # ---- maintenance -------------------------------------------------------
    def sync(self, free, occupied):
        """Apply the map delta. The cost is the set difference, executed in C."""
        t0 = time.perf_counter()
        added_free = free - self.free
        added_occ = occupied - self.occupied
        dropped_free = self.free - free
        dropped_occ = self.occupied - occupied
        self.free.difference_update(dropped_free)
        self.free.update(added_free)
        self.occupied.difference_update(dropped_occ)
        self.occupied.update(added_occ)
        added = len(added_free) + len(added_occ)
        dropped = len(dropped_free) + len(dropped_occ)
        self.frames += 1
        dt = (time.perf_counter() - t0) * 1e3
        self.t_update_ms.append(dt)
        self.delta_cells.append(added + dropped)
        return dt, added + dropped

    # ---- query -------------------------------------------------------------
    def stop_certificate(self, position, velocity, radius=.4330, latency=.467,
                         decel=2.85, lookahead=.0, step=.02, unknown_vetoes=True,
                         exact=None):
        """Is there a certified stop from here (or from the lookahead pose)?

        The sweep follows +v, the direction the body continues to travel while
        braking.  It is the braking path the certified-stop law states,
        d = tau*|v| + |v|^2/(2a), sampled every 2 cm with the inscribed body
        radius. An occupied label anywhere on the sweep vetoes the certificate;
        an unlabelled cell vetoes it too, because this query is asked at
        epsilon = 0. `lookahead` shifts the query pose by v*lookahead first,
        which is the predictive form: ask about the state one decision
        interval from now, not the current one.

        ``exact=True`` (or ``WM_EXACT_VOLUME=1``) replaces the 3x3x3 centre
        block by the closed capsule--AABB predicate: the cube is a failure only
        when its face comes within the radius of the sampled polyline.  The
        default remains the historical centre predicate so archived runs can
        be reproduced.
        """
        if exact is None:
            exact = _exact_enabled()
        t0 = time.perf_counter()
        p = np.asarray(position, dtype=float)
        v = np.asarray(velocity, dtype=float)
        if lookahead > 0.:
            p = p + v * lookahead
        speed = float(np.linalg.norm(v))
        brake = latency * speed + speed * speed / (2. * decel)
        direction = (v / speed) if speed > 1e-9 else np.zeros(3)
        stations = max(1, int(np.ceil(brake / step)))
        if exact:
            points = np.array([p + direction * (brake * i / stations)
                               for i in range(stations + 1)])
            capsule_hits = _exact_module()
            r = capsule_hits(points, radius, self.free, self.occupied,
                             cell=self.cell)
            unknown, occupied = r['unknown'], r['occupied']
            checked = r['cells']
            free_hits = 0
            first = None if r['first_station'] is None else round(
                brake * r['first_station'] / stations, 4)
            verdict = ('certified' if occupied == 0 and (unknown == 0 or not unknown_vetoes)
                       else 'occupied' if occupied else 'unknown')
            dt = (time.perf_counter() - t0) * 1e3
            self.t_query_ms.append(dt)
            return dict(verdict=verdict, speed_m_s=round(speed, 6),
                        brake_m=round(brake, 4), lookahead_s=lookahead,
                        stations=stations + 1,
                        first_offence_m=first,
                        cells=checked, free_cells=free_hits,
                        occupied_cells=occupied, unknown_cells=unknown,
                        radius_m=radius, latency_s=latency, decel_m_s2=decel,
                        geometry='exact_capsule_aabb',
                        query_ms=round(dt, 4))
        offsets = cube_offsets(radius / self.cell)
        first = None
        unknown = 0
        occupied = 0
        checked = 0
        free_hits = 0
        cell = self.cell
        for i in range(stations + 1):
            point = p + direction * (brake * i / stations)
            base = np.round(point / cell)
            for dx, dy, dz in offsets:
                key = ((base[0] + dx) * cell,
                       (base[1] + dy) * cell,
                       (base[2] + dz) * cell)
                checked += 1
                if key in self.occupied:
                    occupied += 1
                    if first is None:
                        first = float(brake * i / stations)
                elif key in self.free:
                    free_hits += 1
                else:
                    unknown += 1
                    if unknown_vetoes and first is None:
                        first = float(brake * i / stations)
        verdict = ('certified' if occupied == 0 and (unknown == 0 or not unknown_vetoes)
                   else 'occupied' if occupied else 'unknown')
        dt = (time.perf_counter() - t0) * 1e3
        self.t_query_ms.append(dt)
        return dict(verdict=verdict, speed_m_s=round(speed, 6),
                    brake_m=round(brake, 4), lookahead_s=lookahead,
                    stations=stations + 1,
                    first_offence_m=None if first is None else round(first, 4),
                    cells=checked, free_cells=free_hits,
                    occupied_cells=occupied, unknown_cells=unknown,
                    radius_m=radius, latency_s=latency, decel_m_s2=decel,
                    query_ms=round(dt, 4))


def summarize(values):
    """p50/p95/p99/max of a millisecond series, plus the count of samples."""
    if not values:
        return dict(n=0)
    a = np.asarray(values, dtype=float)
    return dict(n=int(a.size), p50=round(float(np.percentile(a, 50)), 4),
                p95=round(float(np.percentile(a, 95)), 4),
                p99=round(float(np.percentile(a, 99)), 4),
                max=round(float(a.max()), 4), mean=round(float(a.mean()), 4))
