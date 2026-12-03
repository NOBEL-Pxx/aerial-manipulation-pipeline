#!/usr/bin/env python3
"""Independent continuous-time audit of published PolynomialTrajectory YAMLs.

This script re-reads the raw polynomial coefficients and samples them at 20,000
points per segment (4x the R0.3 evaluator), then reports three independent
states per run:

  TRAJECTORY_PUBLISHED
  OPTIMIZER_RETURN_OK
  TRAJECTORY_FEASIBLE

It is an independent re-evaluation, not a new planner run. Collision is only
reported when a captured map.npy exists; for the original tasks no map was
captured, so full-body collision remains NOT_EVALUATED.
"""
import json
import math
import os
import re
import sys

import numpy as np
import yaml

ROOT = sys.argv[1] if len(sys.argv) > 1 else r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\R0"
OUT = os.path.join(ROOT, "reports", "continuous_time_audit")
os.makedirs(OUT, exist_ok=True)
G = 9.81


def load_yaml(path):
    with open(path) as f:
        docs = [d for d in yaml.safe_load_all(f) if d]
    if len(docs) != 1:
        raise RuntimeError("expected one non-empty YAML document in %s, got %d" % (path, len(docs)))
    return docs[0]


def segments(msg):
    order = msg["order"]
    shift = 0
    out = []
    for k, n in enumerate(order):
        n = int(n) + 1
        c = np.stack([
            msg["coef_x"][shift:shift + n],
            msg["coef_y"][shift:shift + n],
            msg["coef_z"][shift:shift + n],
        ], axis=0)[:, ::-1]
        out.append((float(msg["time"][k]), c))
        shift += n
    assert shift == len(msg["coef_x"]) == len(msg["coef_y"]) == len(msg["coef_z"])
    return out


def eval_poly(c, tau, deriv=0):
    p = np.zeros(3)
    for j in range(deriv, c.shape[1]):
        p += math.factorial(j) / math.factorial(j - deriv) * c[:, j] * tau ** (j - deriv)
    return p


def sample(segs, n_per_seg=20000):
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


def euler_from_R(R):
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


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


def launch_info(path):
    info = {"ret_phase1": None, "ret_phase2": None, "final_cost": None,
            "optimization_ms": None, "duration_s": None}
    if not os.path.exists(path):
        return info
    text = open(path, errors="replace").read()
    for key, pat in (("ret_phase1", r"phase1 ret=([0-9\-]+)"),
                     ("ret_phase2", r"phase2 ret=([0-9\-]+)"),
                     ("final_cost", r"Final cost:\s*([0-9.eE+\-]+)"),
                     ("optimization_ms", r"Optimization time usage:\s*([0-9.eE+\-]+)\s*ms"),
                     ("duration_s", r"Total Duration:\s*([0-9.eE+\-]+)")):
        m = re.findall(pat, text)
        if m:
            info[key] = float(m[-1]) if key != "ret_phase1" and key != "ret_phase2" else int(m[-1])
    return info


def audit_case(name, task, res_dir, log_path, limits, target=None):
    body_path = os.path.join(res_dir, "trajectory.yaml")
    arm_path = os.path.join(res_dir, "trajectory_arm.yaml")
    published = os.path.exists(body_path) and os.path.getsize(body_path) > 0 and \
        os.path.exists(arm_path) and os.path.getsize(arm_path) > 0
    info = launch_info(log_path)
    out = {
        "case": name,
        "task": task,
        "result_dir": res_dir,
        "TRAJECTORY_PUBLISHED": bool(published),
        "OPTIMIZER_RETURN_OK": ("true" if info["ret_phase1"] == 1 and info["ret_phase2"] == 1
                                else ("false" if info["ret_phase1"] is not None else "NOT_REPORTED")),
        "TRAJECTORY_FEASIBLE": "NO_TRAJECTORY",
        "launch": info,
    }
    if not published:
        out["reason"] = "empty /trajectory or /trajectory_arm"
        return out

    bmsg = load_yaml(body_path)
    amsg = load_yaml(arm_path)
    bsegs = segments(bmsg)
    asegs = segments(amsg)
    if [s[0] for s in bsegs] != [s[0] for s in asegs]:
        raise RuntimeError("body/arm segment durations differ")
    bs = sample(bsegs, 20000)
    as_ = sample(asegs, 20000)

    p = bs[:, 3:6]
    v = bs[:, 6:9]
    a = bs[:, 9:12]
    j = bs[:, 12:15]
    vnorm = np.linalg.norm(v, axis=1)
    jnorm = np.linalg.norm(j, axis=1)
    Rs, thrust = [], []
    for ai in a:
        R, tn = flat_attitude(ai, 0.0)
        Rs.append(R)
        thrust.append(tn)
    Rs = np.array(Rs)
    thrust = np.array(thrust)
    omegas = []
    for i in range(len(Rs)):
        if i == 0:
            dt = bs[1, 1] - bs[0, 1]
            dR = (Rs[1] - Rs[0]) / dt
        elif i == len(Rs) - 1:
            dt = bs[-1, 1] - bs[-2, 1]
            dR = (Rs[-1] - Rs[-2]) / dt
        else:
            dt = bs[i + 1, 1] - bs[i - 1, 1]
            dR = (Rs[i + 1] - Rs[i - 1]) / dt
        W = Rs[i].T @ dR
        omegas.append([W[2, 1], W[0, 2], W[1, 0]])
    wnorm = np.linalg.norm(np.array(omegas), axis=1)

    pa = as_[:, 3:6]
    va = as_[:, 6:9]
    vanorm = np.linalg.norm(va, axis=1)
    ee = np.array([p[i] + Rs[i] @ pa[i] for i in range(len(p))])
    ee_speed = np.linalg.norm(np.diff(ee, axis=0) / np.diff(bs[:, 1])[:, None], axis=1)

    # full-body workspace necessary condition: Delta arm length <= upper+lower.
    arm_norm = np.linalg.norm(pa, axis=1)
    workspace_ok = bool(arm_norm.max() <= 0.2600001)
    checks = {
        "body_velocity_max_mps": float(vnorm.max()),
        "body_velocity_ok": bool(vnorm.max() <= limits["vel"] + 1e-9),
        "body_rate_max_radps": float(wnorm.max()),
        "body_rate_ok": bool(wnorm.max() <= limits["rate"] + 1e-9),
        "arm_velocity_max_mps": float(vanorm.max()),
        "arm_velocity_ok": bool(vanorm.max() <= limits["arm"] + 1e-9),
        "thrust_min_mps2": float(thrust.min()),
        "thrust_max_mps2": float(thrust.max()),
        "thrust_ok": bool(thrust.min() >= limits["thrust_min"] - 1e-9 and
                          thrust.max() <= limits["thrust_max"] + 1e-9),
        "arm_norm_max_m": float(arm_norm.max()),
        "arm_workspace_norm_ok": workspace_ok,
    }
    out.update({
        "total_duration_s": float(bs[-1, 1]),
        "body_max_speed_mps": checks["body_velocity_max_mps"],
        "body_max_speed_time_s": float(bs[vnorm.argmax(), 1]),
        "body_max_rate_radps": checks["body_rate_max_radps"],
        "body_max_rate_time_s": float(bs[wnorm.argmax(), 1]),
        "arm_max_speed_mps": checks["arm_velocity_max_mps"],
        "arm_max_speed_time_s": float(bs[vanorm.argmax(), 1]),
        "ee_max_speed_mps": float(ee_speed.max()),
        "thrust_min_mps2": checks["thrust_min_mps2"],
        "thrust_max_mps2": checks["thrust_max_mps2"],
        "arm_norm_max_m": checks["arm_norm_max_m"],
        "checks": checks,
    })

    # optional map clearance: only EE point vs captured point cloud.
    map_path = os.path.join(res_dir, "map.npy")
    if os.path.exists(map_path):
        mp = np.load(map_path)
        try:
            from scipy.spatial import cKDTree
            tree = cKDTree(mp)
            d, _ = tree.query(ee, k=1)
            out["ee_to_map_min_clearance_m"] = float(d.min())
            out["ee_to_map_min_clearance_time_s"] = float(bs[int(d.argmin()), 1])
        except Exception as e:
            out["ee_to_map_min_clearance_m"] = "NOT_EVALUATED"
            out["ee_clearance_error"] = str(e)
    else:
        out["ee_to_map_min_clearance_m"] = "NOT_EVALUATED"

    dynamic_ok = all(checks[k] for k in ("body_velocity_ok", "body_rate_ok",
                                         "arm_velocity_ok", "thrust_ok", "arm_workspace_norm_ok"))
    if not dynamic_ok:
        out["TRAJECTORY_FEASIBLE"] = "false"
        failed = [k for k in ("body_velocity_ok", "body_rate_ok", "arm_velocity_ok",
                              "thrust_ok", "arm_workspace_norm_ok") if not checks[k]]
        out["feasibility_failed_checks"] = failed
    elif out.get("ee_to_map_min_clearance_m") not in (None, "NOT_EVALUATED"):
        # EE clearance is not full-body collision clearance; keep unverified.
        out["TRAJECTORY_FEASIBLE"] = "UNVERIFIED"
        out["feasibility_note"] = "dynamic checks pass; only EE-to-map clearance checked, no full-body capsule sweep"
    else:
        out["TRAJECTORY_FEASIBLE"] = "UNVERIFIED"
        out["feasibility_note"] = "dynamic checks pass; collision not evaluated"
    return out


def main():
    limits = {
        "grasp": {"vel": 5.0, "rate": 1.5, "arm": 0.15, "thrust_min": 3.0, "thrust_max": 15.0},
        "lift": {"vel": 1.0, "rate": 1.5, "arm": 0.15, "thrust_min": 3.0, "thrust_max": 15.0},
        "write": {"vel": 1.5, "rate": 1.5, "arm": 0.15, "thrust_min": 3.0, "thrust_max": 15.0},
        "pull": {"vel": 1.0, "rate": 1.5, "arm": 0.15, "thrust_min": 3.0, "thrust_max": 15.0},
    }
    cases = [
        ("original/grasp", "grasp", os.path.join(ROOT, "results/original/grasp")),
        ("original/lift", "lift", os.path.join(ROOT, "results/original/lift")),
        ("original/write", "write", os.path.join(ROOT, "results/original/write")),
        ("original/pull", "pull", os.path.join(ROOT, "results/original/pull")),
        ("table1/active_tilt20", "grasp", os.path.join(ROOT, "results/table1/tilt20")),
        ("table1/ablated030_tilt20", "grasp", os.path.join(ROOT, "results/table1_ablated/tilt20_ablated030")),
        ("table1/truehollow030_tilt20", "grasp", os.path.join(ROOT, "results/table1_hollow030/tilt20_hollow030")),
    ]
    results = []
    for name, task, res in cases:
        log = os.path.join(res, "launch.log")
        results.append(audit_case(name, task, res, log, limits[task]))
    with open(os.path.join(OUT, "continuous_time_audit.json"), "w") as f:
        json.dump(results, f, indent=2)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
