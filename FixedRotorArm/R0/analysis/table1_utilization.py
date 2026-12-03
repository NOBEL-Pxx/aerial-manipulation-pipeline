#!/usr/bin/env python3
"""Compute Table I-style SFC utilization for a captured planner run.

Definitions used here (independent reconstruction, not the authors' unknown
voxel code):
  * target point is supplied on the command line (default object centre).
  * free space inside the 0.5 m sphere is sampled on a deterministic grid.
  * the inclined desk is a solid prism under the fitted top plane inside the
    0.6 x 0.6 m footprint; a sample is blocked iff it lies inside that prism.
  * SFC coverage is the union of captured convex polyhedra, using
    n_i . (x - p_i) <= 0 as the interior test.
  * utilization = covered free samples / all free samples.

The script prints several variants because the paper does not state whether
the denominator includes free space below the planner's z>=0.5 lower bound.
"""
import json
import sys

import numpy as np

OUTDIR = sys.argv[1]
TARGET = np.array([float(x) for x in sys.argv[2].split(",")]) if len(sys.argv) > 2 else np.array([0.0, 0.0, 0.6])
ACTIVE = [int(x) for x in sys.argv[3].split(",")] if len(sys.argv) > 3 else [1, 2]
RADIUS = 0.5


def load_polys():
    with open(f"{OUTDIR}/polyhedra.json") as f:
        data = json.load(f)
    polys = []
    for p in data:
        n = np.asarray(p["normals"], dtype=float)
        q = np.asarray(p["points"], dtype=float)
        polys.append((n, q))
    return polys


def fit_surface(map_points):
    # top z in each 1 cm (x,y) cell; fit z = a + b*x + c*y
    ix = np.round(map_points[:, 0] / 0.01).astype(np.int64)
    iy = np.round(map_points[:, 1] / 0.01).astype(np.int64)
    keys = ix * 100000 + iy
    order = np.argsort(map_points[:, 2])
    top = {}
    for k, x, y, z in zip(keys[order], map_points[order, 0], map_points[order, 1], map_points[order, 2]):
        top[(k, x, y)] = z
    # simpler: unique key with last (highest) value
    d = {}
    for k, x, y, z in zip(keys[order], map_points[order, 0], map_points[order, 1], map_points[order, 2]):
        d[int(k)] = (x, y, z)
    pts = np.array(list(d.values()))
    A = np.column_stack([np.ones(len(pts)), pts[:, 0], pts[:, 1]])
    coef, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
    return coef, pts


def main():
    mp = np.load(f"{OUTDIR}/map.npy")
    coef, top = fit_surface(mp)
    a, b, c = coef
    print(f"surface_fit z = {a:.6f} + {b:.6f} x + {c:.6f} y")
    print(f"map_footprint x [{mp[:,0].min():.4f},{mp[:,0].max():.4f}] y [{mp[:,1].min():.4f},{mp[:,1].max():.4f}]")
    # footprint bounds from top cells
    xmin, xmax = top[:, 0].min(), top[:, 0].max()
    ymin, ymax = top[:, 1].min(), top[:, 1].max()

    # deterministic grid in the sphere
    n = 80
    lin = np.linspace(-RADIUS, RADIUS, n)
    X, Y, Z = np.meshgrid(lin, lin, lin, indexing="xy")
    pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1) + TARGET
    inside_sphere = np.sum((pts - TARGET) ** 2, axis=1) <= RADIUS ** 2 + 1e-12
    pts = pts[inside_sphere]
    zsurf = a + b * pts[:, 0] + c * pts[:, 1]
    in_foot = (pts[:, 0] >= xmin) & (pts[:, 0] <= xmax) & (pts[:, 1] >= ymin) & (pts[:, 1] <= ymax)
    blocked = in_foot & (pts[:, 2] >= 0.0) & (pts[:, 2] <= zsurf)
    free = ~blocked
    print(f"samples in sphere: {len(pts)}, free: {free.sum()} ({100*free.mean():.2f}%)")

    polys = load_polys()
    covered = np.zeros(len(pts), dtype=bool)
    for name, subset in (("all", range(len(polys))), (f"active{ACTIVE}", ACTIVE)):
        cov = np.zeros(len(pts), dtype=bool)
        for i in subset:
            nrm, q = polys[i]
            # inside if all halfspaces <= tol
            val = np.einsum("ij,kj->ik", nrm, pts) - np.einsum("ij,ij->i", nrm, q)[:, None]
            cov |= np.all(val <= 1e-7, axis=0)
        covered = cov
        print(f"coverage[{name}] free={100*(cov & free).sum()/free.sum():.3f}% "
              f"free_z>=0.5={100*(cov & free & (pts[:,2]>=0.5)).sum()/(free & (pts[:,2]>=0.5)).sum():.3f}% "
              f"above_surface_free={100*(cov & free & (pts[:,2]>=zsurf)).sum()/(free & (pts[:,2]>=zsurf)).sum():.3f}% "
              f"above_surface_in_foot={100*(cov & free & (pts[:,2]>=zsurf) & in_foot).sum()/(free & (pts[:,2]>=zsurf) & in_foot).sum():.3f}%")
        print(f"  free_count={free.sum()} covered_free={(cov & free).sum()} covered_free_z={(cov & free & (pts[:,2]>=0.5)).sum()} "
              f"above_surface_in_foot_count={(free & (pts[:,2]>=zsurf) & in_foot).sum()}")

    # also report whether target is inside polyhedra
    for i, (nrm, q) in enumerate(polys):
        val = nrm @ TARGET - np.einsum("ij,ij->i", nrm, q)
        print(f"target inside poly {i}: {bool((val <= 1e-7).all())} max={val.max():.6f}")


if __name__ == "__main__":
    main()
