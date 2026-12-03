import numpy as np
from geometry_volume import segment_box_distance
from audit_voxel_volume import segment_box_distance as legacy


def ternary(p0, p1, lo, hi):
    a, b = 0.0, 1.0
    d = p1 - p0
    for _ in range(120):
        m1 = a + (b - a) / 3.0
        m2 = b - (b - a) / 3.0
        q1, q2 = p0 + m1 * d, p0 + m2 * d
        e1 = np.maximum(np.maximum(lo - q1, q1 - hi), 0.0)
        e2 = np.maximum(np.maximum(lo - q2, q2 - hi), 0.0)
        if e1 @ e1 <= e2 @ e2:
            b = m2
        else:
            a = m1
    q = p0 + 0.5 * (a + b) * d
    e = np.maximum(np.maximum(lo - q, q - hi), 0.0)
    return float(np.sqrt(e @ e))

rng = np.random.default_rng(7)
mx = 0.0
for k in range(500):
    p0 = rng.normal(size=3) * 3
    p1 = p0 + rng.normal(size=3) * 2
    lo = rng.normal(size=3) * 2
    hi = lo + rng.uniform(0.05, 1.0, size=3)
    a = segment_box_distance(p0, p1, lo, hi)
    b = ternary(p0, p1, lo, hi)
    mx = max(mx, abs(a - b))

cases = {
    'face_touch': ([0, 0, 8], [0, 0, 7.9], [-0.5, -0.5, 7.0], [0.5, 0.5, 7.5]),
    'corner_touch': ([0, 0, 8], [0, 0, 7.9], [-0.5, -0.5, 7.0], [0.5, 0.5, 7.0]),
    'edge_gap': ([0, 0, 8], [0, 0, 7.9], [-0.5, -0.5, 7.0], [0.5, 0.0, 7.0]),
    'inside': ([0, 0, 0], [1, 0, 0], [-0.5, -0.5, -0.5], [0.5, 0.5, 0.5]),
    'parallel': ([-2, 0, 0], [2, 0, 0], [-0.5, -0.5, -0.5], [0.5, 0.5, 0.5]),
}
for name, (p0, p1, lo, hi) in cases.items():
    d = segment_box_distance(np.array(p0, float), np.array(p1, float), np.array(lo, float), np.array(hi, float))
    print(name, d)
print('max analytic-vs-ternary', mx)
print('legacy agree', segment_box_distance(np.array([0.,0.,8.]), np.array([0.,0.,7.98]),
                                           np.array([-.375,-.375,7.5]), np.array([.375,.375,8.25])) ==
      legacy(np.array([0.,0.,8.]), np.array([0.,0.,7.98]), np.array([-.375,-.375,7.5]), np.array([.375,.375,8.25])))
