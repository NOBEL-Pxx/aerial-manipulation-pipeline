import numpy as np

import campus_inspection as ci

CELL = ci.TUBE_CELL


def voxel(x, y, z):
    return (round(x/CELL)*CELL, round(y/CELL)*CELL, round(z/CELL)*CELL)


a, b = np.array([0., 0., 8.]), np.array([40., 0., 8.])

# 1. Empty map -> coverage must be exactly 0 and gate must be undecidable.
occupied, free = set(), set()
k0, t0 = ci.tube_counts(a, b, occupied, free, 8.)
print("empty  known=%d total=%d cov=%.3f" % (k0, t0, ci.tube_coverage(a, b, occupied, free, 8.)))

# 2. Fill the tube with known_free -> coverage must be 1.0 and gate clear.
pts = np.linspace(a[:2], b[:2], 200)
for p in pts:
    for dx in (-0.75, 0., 0.75):
        for dy in (-0.75, 0., 0.75):
            for z in (7.25, 8.0, 8.75):
                free.add(voxel(p[0]+dx, p[1]+dy, z))
k1, t1 = ci.tube_counts(a, b, occupied, free, 8.)
print("filled known=%d total=%d cov=%.3f" % (k1, t1, ci.tube_coverage(a, b, occupied, free, 8.)))

# 3. Half-filled -> coverage must be strictly between 0 and 1.
free_half = {q for q in free if q[0] < 20.}
k2, t2 = ci.tube_counts(a, b, occupied, free_half, 8.)
print("half   known=%d total=%d cov=%.3f" % (k2, t2, ci.tube_coverage(a, b, occupied, free_half, 8.)))

# 4. Determinism: same inputs twice must agree bit-for-bit.
k3, t3 = ci.tube_counts(a, b, occupied, free_half, 8.)
print("determinism", (k2, t2) == (k3, t3))

# 5. Gate truth table.
print("gate(0.20, 5.0) ->", ci.segment_gate(0.20, 5.0))
print("gate(0.80, 0.4) ->", ci.segment_gate(0.80, 0.4))
print("gate(0.80, 5.0) ->", ci.segment_gate(0.80, 5.0))

# 6. route_evidence exposes coverage and gate; unknown space must not read as clear.
boxes = np.array([[[100., 100., 0.], [110., 110., 8.]]])
facade = np.array([101., 101., 8.])
ev = ci.route_evidence(a, [b], boxes, occupied, facade, free)
ev_empty = ci.route_evidence(a, [b], boxes, occupied, facade, set())
ev_full = ci.route_evidence(a, [b], boxes, occupied, facade, free)
for name, e in (("empty", ev_empty), ("full", ev_full)):
    print("%-6s cov=%.3f gate=%-12s clearance=%.2f" %
          (name, e["coverage"], e["gate"], e["predicted_clearance_m"]))
print("empty gate == undecidable:", ev_empty["gate"] == "undecidable")
print("full gate == clear:", ev_full["gate"] == "clear")
