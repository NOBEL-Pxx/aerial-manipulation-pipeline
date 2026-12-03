"""Conformance tests for the exact capsule--AABB predicate.

The audit has reversed twice, first on coordinates and then on volume.  These
tests fix the geometry contract independently of the audit: analytic cases for
face, edge, corner, inside, zero-length and boundary contact, a long segment
through many cells, random agreement with an independent ternary search, and
invariance under axis permutations and sign flips.

Outputs results/continuous_volume_r32/geometry_conformance.json.
"""
import json, itertools, math, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from geometry_volume import segment_box_distance, point_box_distance, segment_box_hits

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'results/continuous_volume_r32'
TOL = 1e-9


def ternary(p0, p1, lo, hi, iters=160):
    a, b = 0.0, 1.0
    d = p1 - p0
    for _ in range(iters):
        m1 = a + (b - a) / 3.0
        m2 = b - (b - a) / 3.0
        e1 = np.maximum(np.maximum(lo - (p0 + m1 * d), (p0 + m1 * d) - hi), 0.0)
        e2 = np.maximum(np.maximum(lo - (p0 + m2 * d), (p0 + m2 * d) - hi), 0.0)
        if e1 @ e1 <= e2 @ e2:
            b = m2
        else:
            a = m1
    q = p0 + 0.5 * (a + b) * d
    e = np.maximum(np.maximum(lo - q, q - hi), 0.0)
    return float(np.sqrt(e @ e))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cube_lo, cube_hi = np.array([0., 0., 0.]), np.array([1., 1., 1.])
    cases = {
        'inside': ((.5, .5, .5), (.6, .6, .6), 0.0),
        'face_gap': ((.5, .5, 1.4), (.5, .5, 1.5), 0.4),
        'face_contact': ((.5, .5, 1.0), (.5, .5, 1.4), 0.0),
        'edge': ((1.5, 1.5, 0.0), (1.5, 1.5, 1.0), math.sqrt(0.5)),
        'corner': ((1.5, 1.5, 1.5), (1.6, 1.6, 1.6), math.sqrt(3) * 0.5),
        'corner_touch': ((1.4, 1.4, 1.4), (1.5, 1.5, 1.5), math.sqrt(3) * 0.4),
        'parallel_face': ((.5, .5, 1.2), (.5, .5, 1.6), 0.2),
        'zero_length_outside': ((2.0, .5, .5), (2.0, .5, .5), 1.0),
        'endpoint_inside': ((.5, .5, .5), (1.5, .5, .5), 0.0),
        'long_segment_multi_cell': ((-5.0, .5, .5), (6.0, .5, .5), 0.0),
    }
    rows = []
    for name, (p0, p1, expected) in cases.items():
        d = segment_box_distance(np.array(p0, float), np.array(p1, float), cube_lo, cube_hi)
        rows.append(dict(case=name, distance=d, expected=expected,
                         pass_=abs(d - expected) <= 1e-9))

    # Boundary semantics: d == r is a closed contact (fail), d > r is clear.
    hit_eq, d_eq = segment_box_hits(np.array([.5, .5, 1.4]), np.array([.5, .5, 1.5]),
                                    cube_lo, cube_hi, 0.4)
    hit_gt, d_gt = segment_box_hits(np.array([.5, .5, 1.4 + 1e-6]), np.array([.5, .5, 1.5]),
                                    cube_lo, cube_hi, 0.4)
    boundary = dict(distance_at_radius=d_eq, hit_at_radius=bool(hit_eq),
                    distance_above_radius=d_gt, hit_above_radius=bool(hit_gt),
                    pass_=bool(hit_eq) and (not bool(hit_gt)))

    rng = np.random.default_rng(11)
    max_diff = 0.0
    for _ in range(1000):
        p0 = rng.normal(size=3) * 4
        p1 = p0 + rng.normal(size=3) * 4
        lo = rng.normal(size=3) * 3
        hi = lo + rng.uniform(0.02, 2.0, size=3)
        d = segment_box_distance(p0, p1, lo, hi)
        t = ternary(p0, p1, lo, hi)
        max_diff = max(max_diff, abs(d - t))

    # Axis permutation and sign flip must not change a distance.
    transforms = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product([1, -1], repeat=3):
            transforms.append((perm, signs))
    p0 = np.array([.5, .5, 1.4]); p1 = np.array([.5, .5, 1.5])
    lo = np.array([0., 0., 0.]); hi = np.array([1., 1., 1.])
    base = segment_box_distance(p0, p1, lo, hi)
    worst = 0.0
    for perm, signs in transforms:
        s = np.array(signs, float)
        a = p0[list(perm)] * s; b = p1[list(perm)] * s
        l = lo[list(perm)] * s; h = hi[list(perm)] * s
        low, high = np.minimum(l, h), np.maximum(l, h)
        worst = max(worst, abs(segment_box_distance(a, b, low, high) - base))

    result = dict(cases=rows,
                  boundary=boundary,
                  random_cases=1000,
                  random_max_abs_diff=max_diff,
                  transforms=len(transforms),
                  transform_max_abs_diff=worst,
                  all_pass=all(r['pass_'] for r in rows) and boundary['pass_']
                           and max_diff <= 1e-9 and worst <= 1e-12)
    (OUT / 'geometry_conformance.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
