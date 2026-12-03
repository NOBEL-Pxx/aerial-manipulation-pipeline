import numpy as np

import campus_inspection as ci

CELL = ci.TUBE_CELL


def voxel(x, y, z):
    return (round(x/CELL)*CELL, round(y/CELL)*CELL, round(z/CELL)*CELL)


a, b = np.array([0., 0., 8.]), np.array([60., 0., 8.])

# 1. Empty map -> coverage 0, gate undecidable.
occupied, free = set(), set()
k0, t0 = ci.tube_counts(a, b, occupied, free, 8.)
print("empty      known=%d total=%d cov=%.3f" % (k0, t0, ci.tube_coverage(a, b, occupied, free, 8.)))

# 2. Fill only the FIRST 15 m -> ahead_coverage must be high, whole-leg stays low.
pts = np.linspace([0., 0.], [15., 0.], 120)
for p in pts:
    for dx in (-0.75, 0., 0.75):
        for dy in (-0.75, 0., 0.75):
            for z in (7.25, 8.0, 8.75):
                free.add(voxel(p[0]+dx, p[1]+dy, z))
print("front15    ahead=%.3f  whole=%.3f" %
      (ci.ahead_coverage(a, b, occupied, free, 8.), ci.tube_coverage(a, b, occupied, free, 8.)))

# 3. Fill the whole 60 m -> ahead must stay high, whole must rise.
pts = np.linspace([0., 0.], [60., 0.], 400)
for p in pts:
    for dx in (-0.75, 0., 0.75):
        for dy in (-0.75, 0., 0.75):
            for z in (7.25, 8.0, 8.75):
                free.add(voxel(p[0]+dx, p[1]+dy, z))
print("all60      ahead=%.3f  whole=%.3f" %
      (ci.ahead_coverage(a, b, occupied, free, 8.), ci.tube_coverage(a, b, occupied, free, 8.)))

# 4. Determinism.
x1 = ci.ahead_coverage(a, b, occupied, free, 8.)
x2 = ci.ahead_coverage(a, b, occupied, free, 8.)
print("determinism", x1 == x2)

# 5. Gate truth table.
print("gate(0.20,5.0) ->", ci.segment_gate(0.20, 5.0))
print("gate(0.80,0.4) ->", ci.segment_gate(0.80, 0.4))
print("gate(0.80,5.0) ->", ci.segment_gate(0.80, 5.0))

# 6. route_evidence still exposes coverage/gate.
boxes = np.array([[[100., 100., 0.], [110., 110., 8.]]])
facade = np.array([101., 101., 8.])
ev_empty = ci.route_evidence(a, [b], boxes, occupied, facade, set())
ev_full = ci.route_evidence(a, [b], boxes, occupied, facade, free)
print("ev empty gate=%s cov=%.3f | ev full gate=%s cov=%.3f" %
      (ev_empty["gate"], ev_empty["coverage"], ev_full["gate"], ev_full["coverage"]))
