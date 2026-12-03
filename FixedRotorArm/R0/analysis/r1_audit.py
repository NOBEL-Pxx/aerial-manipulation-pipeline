#!/usr/bin/env python3
"""R1 fair-ablation audit for the AM-Planner Table I reconstruction.

This script is independent of the planner.  It re-reads the captured SFC,
published body/arm polynomials, and the frozen desk point cloud.  It reports
geometry validity, SFC coverage (full and active pair separately), the
waypoint-time end-effector error, a separate min EE-object diagnostic, dynamic
constraints, and an approximate full-body capsule clearance.

Definitions fixed before looking at the results:
  * waypoint EE error: at the internal segment boundary whose EE position is
    closest to the object, i.e. the boundary where the task waypoint is applied.
    This is NOT the global minimum EE-object distance over the whole trajectory.
  * min_ee_object_distance: independent diagnostic over all sampled times.
  * SFC coverage: same 0.5 m sphere around the object, same 80^3 deterministic
    grid, same desk-prism free-space definition for every method.
  * active pair: the polyhedra reported by the planner's own inter-point log;
    for A (no active pair generation) this is the single polyhedron assigned to
    the waypoint, and is labelled as a single-poly active set.
  * collision: independent approximation, body capsule (staticR=0.08, vertical
    half length=0.12) plus straight arm capsule (dynar=0.025) against map.npy.
    It is not an exact mesh sweep.  Points within 0.10 m of the object are
    excluded from the clearance because they are the intended grasp contact.
"""
import json
import math
import os
import re
import sys

import numpy as np
import yaml
from scipy.optimize import linprog
from scipy.spatial import cKDTree

G = 9.81
TARGET = np.array([0.0, 0.0, 0.60])
STATIC_R = 0.08
DYNAR = 0.025
VERT_HALF = 0.12
CONTACT_EXCLUDE = 0.10
SFC_TOL = 1e-4
COVERAGE_N = 80


def load_yaml(path):
    with open(path, "r", encoding="utf-8") as f:
        docs = [d for d in yaml.safe_load_all(f) if d is not None]
    if len(docs) != 1:
        raise RuntimeError("expected one non-empty YAML document in %s, got %d" % (path, len(docs)))
    return docs[0]


def segments(msg):
    shift = 0
    out = []
    for k, order in enumerate(msg["order"]):
        n = int(order) + 1
        c = np.stack([
            msg["coef_x"][shift:shift + n],
            msg["coef_y"][shift:shift + n],
            msg["coef_z"][shift:shift + n],
        ], axis=0)[:, ::-1]
        out.append((float(msg["time"][k]), c))
        shift += n
    if shift != len(msg["coef_x"]):
        raise RuntimeError("coefficient count mismatch")
    return out


def eval_poly(c, tau, deriv=0):
    p = np.zeros(3)
    for j in range(deriv, c.shape[1]):
        p += math.factorial(j) / math.factorial(j - deriv) * c[:, j] * tau ** (j - deriv)
    return p


def sample(segs, n_per_seg):
    rows = []
    t0 = 0.0
    for si, (T, c) in enumerate(segs):
        for tau in np.linspace(0.0, 1.0, n_per_seg, endpoint=(si == len(segs) - 1)):
            p = eval_poly(c, tau, 0)
            v = eval_poly(c, tau, 1) / T
            a = eval_poly(c, tau, 2) / (T * T)
            j = eval_poly(c, tau, 3) / (T * T * T)
            rows.append((si, t0 + tau * T, tau, *p, *v, *a, *j))
        t0 += T
    return np.array(rows)


def flat_attitude(a, yaw=0.0):
    f = a + np.array([0.0, 0.0, G])
    n = np.linalg.norm(f)
    if n < 1e-12:
        return np.eye(3), 0.0
    zb = f / n
    xc = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    xb = xc - np.dot(xc, zb) * zb
    xb /= np.linalg.norm(xb)
    yb = np.cross(zb, xb)
    return np.column_stack([xb, yb, zb]), n


def load_polys(path):
    data = json.load(open(path, "r", encoding="utf-8"))
    polys = []
    for item in data:
        n = np.asarray(item["normals"], dtype=float)
        q = np.asarray(item["points"], dtype=float)
        nn = np.linalg.norm(n, axis=1)
        n = n / nn[:, None]
        d = np.einsum("ij,ij->i", n, q)
        polys.append((n, d))
    return polys


def cheb_margin(planes):
    """Maximize the minimum half-space slack over R^3. Positive => nonempty volume."""
    n = np.vstack([p[0] for p in planes])
    d = np.concatenate([p[1] for p in planes])
    A = np.hstack([n, np.ones((len(n), 1))])
    res = linprog(c=np.array([0.0, 0.0, 0.0, -1.0]), A_ub=A, b_ub=d,
                  bounds=[(None, None)] * 4, method="highs")
    if not res.success:
        return None, None
    return float(res.x[3]), res.x[:3]


def inside_margin(poly, x):
    n, d = poly
    return float(np.min(d - n @ x))


def inside(poly, x, tol=SFC_TOL):
    return bool(inside_margin(poly, x) >= -tol)


def fit_surface(mp):
    ix = np.round(mp[:, 0] / 0.01).astype(np.int64)
    iy = np.round(mp[:, 1] / 0.01).astype(np.int64)
    keys = ix * 100000 + iy
    order = np.argsort(mp[:, 2])
    d = {}
    for k, x, y, z in zip(keys[order], mp[order, 0], mp[order, 1], mp[order, 2]):
        d[int(k)] = (x, y, z)
    pts = np.array(list(d.values()))
    A = np.column_stack([np.ones(len(pts)), pts[:, 0], pts[:, 1]])
    coef, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
    return coef, pts


def coverage(polys, mp, active_ids):
    coef, top = fit_surface(mp)
    a, b, c = coef
    xmin, xmax = top[:, 0].min(), top[:, 0].max()
    ymin, ymax = top[:, 1].min(), top[:, 1].max()
    lin = np.linspace(-0.5, 0.5, COVERAGE_N)
    X, Y, Z = np.meshgrid(lin, lin, lin, indexing="xy")
    pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1) + TARGET
    pts = pts[np.sum((pts - TARGET) ** 2, axis=1) <= 0.5 ** 2 + 1e-12]
    zsurf = a + b * pts[:, 0] + c * pts[:, 1]
    in_foot = ((pts[:, 0] >= xmin) & (pts[:, 0] <= xmax) &
               (pts[:, 1] >= ymin) & (pts[:, 1] <= ymax))
    blocked = in_foot & (pts[:, 2] >= 0.0) & (pts[:, 2] <= zsurf)
    free = ~blocked
    above_surface_in_foot = free & (pts[:, 2] >= zsurf) & in_foot
    primary_den = above_surface_in_foot
    if primary_den.sum() == 0:
        primary_den = free

    def mask_for(ids):
        cov = np.zeros(len(pts), dtype=bool)
        for i in ids:
            n, d = polys[i]
            cov |= np.all(n @ pts.T <= d[:, None] + 1e-7, axis=0)
        return cov

    all_ids = list(range(len(polys)))
    out = {
        "target": TARGET.tolist(),
        "radius_m": 0.5,
        "grid": [COVERAGE_N, COVERAGE_N, COVERAGE_N],
        "samples": int(len(pts)),
        "free_space_definition": "0.5 m sphere; above fitted tilted desk surface; inside 0.6 x 0.6 m footprint; below-surface desk prism blocked",
        "free_samples": int(primary_den.sum()),
        "free_fraction_of_sphere_pct": float(100.0 * primary_den.mean()),
        "all_free_samples": int(free.sum()),
        "all_free_fraction_of_sphere_pct": float(100.0 * free.mean()),
        "full_sfc_ids": all_ids,
        "active_ids": active_ids,
        "full_sfc_coverage_pct": float(100.0 * (mask_for(all_ids) & primary_den).sum() / primary_den.sum()),
        "active_pair_coverage_pct": float(100.0 * (mask_for(active_ids) & primary_den).sum() / primary_den.sum()),
        "full_sfc_coverage_all_free_pct": float(100.0 * (mask_for(all_ids) & free).sum() / free.sum()),
        "active_pair_coverage_all_free_pct": float(100.0 * (mask_for(active_ids) & free).sum() / free.sum()),
        "full_sfc_covered_free_samples": int((mask_for(all_ids) & primary_den).sum()),
        "active_pair_covered_free_samples": int((mask_for(active_ids) & primary_den).sum()),
        "surface_fit": {"a": float(a), "b": float(b), "c": float(c)},
    }
    return out


def parse_log(path):
    text = open(path, "r", encoding="utf-8", errors="replace").read()
    info = {}
    m = re.findall(r"phase1 ret=([0-9\-]+) iter=([0-9]+)", text)
    info["ret_phase1"] = int(m[-1][0]) if m else None
    info["iter_phase1"] = int(m[-1][1]) if m else None
    m = re.findall(r"phase2 ret=([0-9\-]+) iter=([0-9]+)", text)
    info["ret_phase2"] = int(m[-1][0]) if m else None
    info["iter_phase2"] = int(m[-1][1]) if m else None
    m = re.findall(r"Final cost:\s*([0-9.eE+\-]+)", text)
    info["objective_cost"] = float(m[-1]) if m else None
    m = re.findall(r"Optimization time usage:\s*([0-9.eE+\-]+)\s*ms", text)
    info["optimization_ms"] = float(m[-1]) if m else None
    m = re.findall(r"\[R1_SFC\] method=(\d+) polys=(\d+) active_count=(\d+)", text)
    info["method_id"] = int(m[-1][0]) if m else None
    info["captured_poly_count"] = int(m[-1][1]) if m else None
    info["active_waypoint_count"] = int(m[-1][2]) if m else None
    m = re.findall(r"\[SE3_PLANNER\]: The inter point is in the polyhedron (\d+) and (\d+)", text)
    info["inter_pair"] = [int(m[-1][0]), int(m[-1][1])] if m else None
    m = re.findall(r"\[R1_ACTIVE\] waypoint=(\d+) poly=(\d+)", text)
    info["waypoint_polys"] = [int(x[1]) for x in m]
    info["manual_tilted_plane_clip"] = bool(re.search(r"\[R1_B\] manual tilted-plane clip", text))
    m = re.findall(r"\[R1_B\] manual tilted-plane clip at target z-([0-9.]+) m", text)
    info["manual_clip_offset_m"] = float(m[-1]) if m else None
    m = re.findall(r"\[R1_ELLIPSOID\] poly=(\d+) center=([0-9.,\-]+) C=([0-9.,\-]+)", text)
    ell = []
    for p, ctr, cmat in m:
        ell.append({"poly": int(p), "center": [float(x) for x in ctr.split(",")],
                    "C": [float(x) for x in cmat.split(",")]})
    info["ellipsoids"] = ell
    return info


def ellipsoid_checks(polys, ell):
    out = []
    for e in ell:
        if e["poly"] >= len(polys):
            out.append({"poly": e["poly"], "valid": False, "reason": "poly index out of range"})
            continue
        C = np.asarray(e["C"], dtype=float).reshape(3, 3)
        ctr = np.asarray(e["center"], dtype=float)
        sym = float(np.max(np.abs(C - C.T)))
        eig = np.linalg.eigvalsh(C)
        spd = bool(sym < 1e-6 and eig.min() > 0)
        margin = inside_margin(polys[e["poly"]], ctr)
        # test 26 surface directions; C may be the ellipsoid shape matrix.
        dirs = []
        for i in range(3):
            for s in (-1.0, 1.0):
                v = np.zeros(3); v[i] = s; dirs.append(v)
        for i in range(3):
            for j in range(i + 1, 3):
                for si in (-1.0, 1.0):
                    for sj in (-1.0, 1.0):
                        v = np.zeros(3); v[i] = si; v[j] = sj; dirs.append(v)
        surf_ok = True
        min_surf_margin = 1e9
        if spd:
            for v in dirs:
                q = ctr + C @ (v / np.linalg.norm(v))
                mm = inside_margin(polys[e["poly"]], q)
                min_surf_margin = min(min_surf_margin, mm)
                if mm < -1e-4:
                    surf_ok = False
        out.append({
            "poly": e["poly"],
            "center_inside": bool(margin >= -1e-4),
            "center_margin_m": float(margin),
            "C_symmetric": bool(sym < 1e-6),
            "C_positive_definite": spd,
            "C_eigenvalues": [float(x) for x in eig],
            "ellipsoid_surface_inside_poly": bool(surf_ok),
            "min_surface_margin_m": float(min_surf_margin) if spd else None,
        })
    return out


def body_collision(p, Rs, ee, mp):
    keep = np.linalg.norm(mp - TARGET, axis=1) > CONTACT_EXCLUDE
    mp = mp[keep]
    tree = cKDTree(mp)
    body_clear = []
    arm_clear = []
    # subsample every second point for speed; still 40k+ continuous samples
    for idx in range(0, len(p), 2):
        R = Rs[idx]
        axis = R[:, 2]
        a0 = p[idx] - VERT_HALF * axis
        a1 = p[idx] + VERT_HALF * axis
        for s in np.linspace(0.0, 1.0, 9):
            q = a0 + s * (a1 - a0)
            dist, _ = tree.query(q)
            body_clear.append(dist - STATIC_R)
        for s in np.linspace(0.0, 1.0, 9):
            q = p[idx] + s * (ee[idx] - p[idx])
            dist, _ = tree.query(q)
            arm_clear.append(dist - DYNAR)
    body_clear = np.asarray(body_clear)
    arm_clear = np.asarray(arm_clear)
    return {
        "method": "APPROX_BODY_CAPSULE_PLUS_STRAIGHT_ARM_CAPSULE",
        "body_radius_m": STATIC_R,
        "body_half_length_m": VERT_HALF,
        "arm_radius_m": DYNAR,
        "contact_exclusion_radius_m": CONTACT_EXCLUDE,
        "map_points_used": int(len(mp)),
        "min_body_clearance_m": float(body_clear.min()),
        "min_arm_clearance_m": float(arm_clear.min()),
        "body_collision_points": int((body_clear <= 0.0).sum()),
        "arm_collision_points": int((arm_clear <= 0.0).sum()),
        "collision_free_approx": bool(body_clear.min() > 0.0 and arm_clear.min() > 0.0),
        "note": "Independent capsule approximation, not an exact full-body mesh sweep.",
    }


def geometry_audit(polys, info, bs, ee):
    poly_checks = []
    for i, poly in enumerate(polys):
        margin, center = cheb_margin([poly])
        poly_checks.append({
            "poly": i, "chebyshev_margin_m": margin,
            "interior_point": None if center is None else [float(x) for x in center],
            "nonempty": bool(margin is not None and margin > 0.0),
        })
    adjacent = []
    for i in range(len(polys) - 1):
        margin, center = cheb_margin([polys[i], polys[i + 1]])
        adjacent.append({
            "pair": [i, i + 1], "intersection_chebyshev_margin_m": margin,
            "nonempty_intersection": bool(margin is not None and margin > 0.0),
        })
    target_margins = [inside_margin(poly, TARGET) for poly in polys]
    target_polys = [i for i, m in enumerate(target_margins) if m >= 0.0]
    # body trajectory inside union: for each sample use the best polyhedron slack
    poly_best = []
    for i, (n, d) in enumerate(polys):
        slack = d[:, None] - n @ bs[:, 3:6].T
        poly_best.append(np.min(slack, axis=0))
    best = np.max(np.stack(poly_best, axis=0), axis=0)
    inside_any = best >= -SFC_TOL
    max_viol = float(max(0.0, -best.min()))
    sfc_body_ok = bool(inside_any.all())
    ell = ellipsoid_checks(polys, info.get("ellipsoids", []))
    return {
        "polys": poly_checks,
        "adjacent_intersections": adjacent,
        "target_margins_m": [float(x) for x in target_margins],
        "target_inside_polys": target_polys,
        "target_inside_any": bool(len(target_polys) > 0),
        "waypoint_poly": info.get("waypoint_polys", [None])[0] if info.get("waypoint_polys") else None,
        "waypoint_target_margin_m": None if not info.get("waypoint_polys") else float(target_margins[info["waypoint_polys"][0]]),
        "waypoint_chebyshev_margin_m": None if not info.get("waypoint_polys") else poly_checks[info["waypoint_polys"][0]]["chebyshev_margin_m"],
        "ellipsoid_checks": ell,
        "ellipsoid_data_consistent": bool(len(ell) > 0 and all(e.get("center_inside") and e.get("C_positive_definite") for e in ell)),
        "trajectory_body_samples": int(len(bs)),
        "trajectory_inside_sfc_union": sfc_body_ok,
        "trajectory_inside_fraction_pct": float(100.0 * inside_any.mean()),
        "trajectory_max_halfspace_violation_m": float(max_viol),
        "manual_clip": {
            "enabled": bool(info.get("manual_tilted_plane_clip")),
            "offset_below_target_m": info.get("manual_clip_offset_m"),
            "outside_target": False,
            "note": "B only: handcrafted tilted-plane clip; independent approximation, not authors' ablation.",
        },
    }


def audit_scene(scene, results_root, out_root):
    d = os.path.join(results_root, scene)
    info = parse_log(os.path.join(d, "launch.log"))
    body_path = os.path.join(d, "trajectory.yaml")
    arm_path = os.path.join(d, "trajectory_arm.yaml")
    published = os.path.exists(body_path) and os.path.getsize(body_path) > 0 and \
        os.path.exists(arm_path) and os.path.getsize(arm_path) > 0
    if not published:
        return {"scene": scene, "TRAJECTORY_PUBLISHED": False, "reason": "missing trajectory"}

    bmsg = load_yaml(body_path)
    amsg = load_yaml(arm_path)
    bsegs = segments(bmsg)
    asegs = segments(amsg)
    if [s[0] for s in bsegs] != [s[0] for s in asegs]:
        raise RuntimeError("body/arm segment durations differ for " + scene)
    bs = sample(bsegs, 20000)
    as_ = sample(asegs, 20000)

    p, v, a = bs[:, 3:6], bs[:, 6:9], bs[:, 9:12]
    vnorm = np.linalg.norm(v, axis=1)
    Rs, thrust = [], []
    for ai in a:
        R, tn = flat_attitude(ai, 0.0)
        Rs.append(R)
        thrust.append(tn)
    Rs = np.array(Rs); thrust = np.array(thrust)
    omegas = []
    for i in range(len(Rs)):
        if i == 0:
            dt = bs[1, 1] - bs[0, 1]; dR = (Rs[1] - Rs[0]) / dt
        elif i == len(Rs) - 1:
            dt = bs[-1, 1] - bs[-2, 1]; dR = (Rs[-1] - Rs[-2]) / dt
        else:
            dt = bs[i + 1, 1] - bs[i - 1, 1]; dR = (Rs[i + 1] - Rs[i - 1]) / dt
        W = Rs[i].T @ dR
        omegas.append([W[2, 1], W[0, 2], W[1, 0]])
    wnorm = np.linalg.norm(np.array(omegas), axis=1)
    pa = as_[:, 3:6]
    vanorm = np.linalg.norm(as_[:, 6:9], axis=1)
    ee = np.array([p[i] + Rs[i] @ pa[i] for i in range(len(p))])
    ee_dist = np.linalg.norm(ee - TARGET, axis=1)
    i_min = int(ee_dist.argmin())

    # Exact waypoint boundary: internal segment boundary with EE closest to object.
    boundary_rows = []
    t0 = 0.0
    for k in range(len(bsegs) - 1):
        T, c = bsegs[k]
        Tn, cn = bsegs[k + 1]
        pb = eval_poly(c, 1.0, 0)
        acc = eval_poly(c, 1.0, 2) / (T * T)
        pab = eval_poly(asegs[k][1], 1.0, 0)
        Rb, _ = flat_attitude(acc, 0.0)
        eeb = pb + Rb @ pab
        boundary_rows.append({"boundary_after_segment": k, "time_s": float(t0 + T),
                              "body": [float(x) for x in pb], "ee": [float(x) for x in eeb],
                              "ee_object_error_m": float(np.linalg.norm(eeb - TARGET))})
        t0 += T
    wp = min(boundary_rows, key=lambda r: r["ee_object_error_m"])

    # Velocity limits from grasp.yaml / launch.
    checks = {
        "body_velocity_max_mps": float(vnorm.max()),
        "body_velocity_limit_mps": 5.0,
        "body_velocity_ok": bool(vnorm.max() <= 5.0 + 1e-9),
        "body_rate_max_radps": float(wnorm.max()),
        "body_rate_limit_radps": 1.5,
        "body_rate_ok": bool(wnorm.max() <= 1.5 + 1e-9),
        "arm_velocity_max_mps": float(vanorm.max()),
        "arm_velocity_limit_mps": 0.15,
        "arm_velocity_ok": bool(vanorm.max() <= 0.15 + 1e-9),
        "thrust_min_mps2": float(thrust.min()),
        "thrust_max_mps2": float(thrust.max()),
        "thrust_ok": bool(thrust.min() >= 3.0 - 1e-9 and thrust.max() <= 15.0 + 1e-9),
        "arm_norm_max_m": float(np.linalg.norm(pa, axis=1).max()),
        "arm_workspace_norm_ok": bool(np.linalg.norm(pa, axis=1).max() <= 0.2600001),
    }
    dynamic_ok = all(checks[k] for k in ("body_velocity_ok", "body_rate_ok",
                                         "arm_velocity_ok", "thrust_ok", "arm_workspace_norm_ok"))

    polys = load_polys(os.path.join(d, "polyhedra.json"))
    geom = geometry_audit(polys, info, bs, ee)

    active_ids = []
    if info.get("inter_pair"):
        active_ids = list(info["inter_pair"])
    elif info.get("waypoint_polys"):
        active_ids = [info["waypoint_polys"][0]]
    if info.get("method_id") == 0:
        active_set_kind = "SINGLE_POLY_ASSIGNED_TO_WAYPOINT"
    else:
        active_set_kind = "ACTIVE_PAIR"
    if not active_ids:
        active_ids = [0]

    mp = np.load(os.path.join(d, "map.npy"))
    cov = coverage(polys, mp, active_ids)
    collision = body_collision(p, Rs, ee, mp)

    optimizer_ok = bool(info.get("ret_phase1") == 1 and info.get("ret_phase2") == 1)
    feasible = bool(optimizer_ok and published and dynamic_ok and
                    collision["collision_free_approx"] and geom["trajectory_inside_sfc_union"])
    valid_success = bool(feasible)
    out = {
        "scene": scene,
        "method_id": info.get("method_id"),
        "method_label": {0: "A_ORIGINAL_SFC", 1: "B_MANUAL_PAIR_APPROX", 2: "C_ACTIVE_GENERATION"}.get(info.get("method_id")),
        "tilt_deg": int(re.search(r"tilt(\d+)", scene).group(1)) if re.search(r"tilt(\d+)", scene) else None,
        "result_dir": d,
        "TRAJECTORY_PUBLISHED": True,
        "OPTIMIZER_RETURN_OK": optimizer_ok,
        "solver": {
            "ret_phase1": info.get("ret_phase1"), "iter_phase1": info.get("iter_phase1"),
            "ret_phase2": info.get("ret_phase2"), "iter_phase2": info.get("iter_phase2"),
            "objective_cost": info.get("objective_cost"),
            "optimization_ms": info.get("optimization_ms"),
        },
        "distance": {
            "waypoint_ee_error_m": wp["ee_object_error_m"],
            "waypoint_time_s": wp["time_s"],
            "waypoint_boundary_after_segment": wp["boundary_after_segment"],
            "waypoint_body_m": wp["body"],
            "waypoint_ee_m": wp["ee"],
            "min_ee_object_distance_m": float(ee_dist.min()),
            "min_ee_object_time_s": float(bs[i_min, 1]),
            "waypoint_rule": "internal segment boundary whose EE is closest to object; not the global EE minimum",
        },
        "coverage": cov,
        "active_set_kind": active_set_kind,
        "geometry": geom,
        "dynamics": {
            "checks": checks,
            "total_duration_s": float(bs[-1, 1]),
            "body_max_rate_time_s": float(bs[wnorm.argmax(), 1]),
            "arm_max_velocity_time_s": float(bs[vanorm.argmax(), 1]),
            "ee_max_speed_mps": float(np.linalg.norm(np.diff(ee, axis=0) / np.diff(bs[:, 1])[:, None], axis=1).max()),
        },
        "collision": collision,
        "TRAJECTORY_FEASIBLE": feasible,
        "VALID_SUCCESS_SAMPLE": valid_success,
        "feasibility_basis": "optimizer_ok && published && dynamic_ok && approx_capsule_collision_free && trajectory_inside_sfc_union",
        "limitations": [
            "collision is an independent capsule approximation, not an exact full-body mesh sweep",
            "B is an independent manual-pair approximation, not the authors' original ablation",
            "continuous-time checks are dense 20k/segment sampling, not a formal proof",
        ],
    }
    with open(os.path.join(out_root, scene + "_metrics.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    with open(os.path.join(out_root, scene + "_geometry.json"), "w", encoding="utf-8") as f:
        json.dump({"scene": scene, "method_label": out["method_label"], "geometry": geom,
                   "coverage": cov}, f, indent=2)
    return out


def main():
    if len(sys.argv) < 4:
        print("usage: r1_audit.py RESULTS_ROOT OUT_ROOT scene1 [scene2 ...]", file=sys.stderr)
        sys.exit(2)
    results_root, out_root = sys.argv[1], sys.argv[2]
    os.makedirs(out_root, exist_ok=True)
    scenes = sys.argv[3:]
    rows = []
    for s in scenes:
        print("AUDIT", s, flush=True)
        rows.append(audit_scene(s, results_root, out_root))
    with open(os.path.join(out_root, "r1_summary.json"), "w", encoding="utf-8") as f:
        json.dump(rows, f, indent=2)
    # compact CSV for human reading
    with open(os.path.join(out_root, "r1_summary.csv"), "w", encoding="utf-8", newline="") as f:
        f.write("scene,method,tilt,ret1,ret2,cost,waypoint_ee_error_m,min_ee_object_distance_m,full_coverage_pct,active_coverage_pct,body_rate,body_vel,arm_vel,collision_free,sfc_inside,feasible,valid_success\n")
        for r in rows:
            if not r.get("TRAJECTORY_PUBLISHED"):
                continue
            s = r["solver"]; dst = r["distance"]; cov = r["coverage"]; dy = r["dynamics"]["checks"]
            f.write("%s,%s,%s,%s,%s,%s,%.9f,%.9f,%.6f,%.6f,%.9f,%.9f,%.9f,%s,%s,%s,%s\n" % (
                r["scene"], r["method_label"], r["tilt_deg"], s["ret_phase1"], s["ret_phase2"],
                s["objective_cost"], dst["waypoint_ee_error_m"], dst["min_ee_object_distance_m"],
                cov["full_sfc_coverage_pct"], cov["active_pair_coverage_pct"],
                dy["body_rate_max_radps"], dy["body_velocity_max_mps"], dy["arm_velocity_max_mps"],
                r["collision"]["collision_free_approx"], r["geometry"]["trajectory_inside_sfc_union"],
                r["TRAJECTORY_FEASIBLE"], r["VALID_SUCCESS_SAMPLE"]))
    print(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
