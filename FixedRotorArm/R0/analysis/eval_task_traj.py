#!/usr/bin/env python3
"""Offline evaluation of AM-Planner PolynomialTrajectory messages for R0.3.

The message stores per-segment coefficients of p(tau), tau in [0,1],
because Trajectory::normalizePosCoeffMat multiplies the k-th coefficient by duration^k.
The message writes them in descending power order, matching getPos().
Derivatives with respect to physical time acquire 1/T factors.

This script only reads the published trajectory YAML files. It does not alter or
re-run the author's planner, and it cannot measure closed-loop tracking because
the author's default launch does not start a controller or rigid-body simulator.
"""
import json
import math
import os
import sys

import numpy as np
import yaml

G = 9.81
ROOT = r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\R0"
OUT = os.environ.get("R0_RESULT_DIR") or os.path.join(ROOT, "results", "analysis")

TASKS = {
    "lift": {
        "dir": "lift",
        "start": [-3.0, 0.0, 1.2],
        "end": [1.0, 0.0, 1.5],
        "object": [0.0, 0.0, 0.6],
        "vel_max": 1.0,
        "thrust_min": 3.0,
        "thrust_max": 15.0,
        "body_rate_max": 1.5,
        "arm_vel_max": 0.15,
        "note": "misc/lift.yaml",
    },
    "grasp": {
        "dir": "grasp",
        "start": [-3.0, 0.0, 1.2],
        "end": [3.0, 0.0, 1.2],
        "object": [0.0, 0.0, 0.6],
        "vel_max": 5.0,
        "thrust_min": 3.0,
        "thrust_max": 15.0,
        "body_rate_max": 1.5,
        "arm_vel_max": 0.15,
        "note": "misc/grasp.yaml; run_in_sim_grasp.launch",
    },
    "write": {
        "dir": "write",
        "start": [-3.0, 0.0, 1.5],
        "end": [3.0, 0.0, 1.5],
        "object": [0.0, 0.0, 0.62],
        "vel_max": 1.5,
        "thrust_min": 3.0,
        "thrust_max": 15.0,
        "body_rate_max": 1.5,
        "arm_vel_max": 0.15,
        "note": "misc/write.yaml; OptRelTol1=1e-8",
    },
    "pull": {
        "dir": "pull",
        "start": [-3.0, 0.0, 1.2],
        "end": [3.0, 0.0, 1.2],
        "object": [0.0, 0.0, 0.63],
        "vel_max": 1.0,
        "thrust_min": 3.0,
        "thrust_max": 15.0,
        "body_rate_max": 1.5,
        "arm_vel_max": 0.15,
        "note": "misc/pull.yaml; OptRelTol1=1e-8",
    },
}


def load_yaml(path):
    with open(path, "r", encoding="utf-8") as f:
        docs = [d for d in yaml.safe_load_all(f) if d is not None]
    if len(docs) != 1:
        raise RuntimeError("expected exactly one non-empty YAML document in %s, got %d" % (path, len(docs)))
    return docs[0]


def segments(msg):
    order = msg["order"]
    shift = 0
    out = []
    for k, T in enumerate(msg["time"]):
        n = order[k] + 1
        c = np.stack([
            msg["coef_x"][shift:shift + n],
            msg["coef_y"][shift:shift + n],
            msg["coef_z"][shift:shift + n],
        ], axis=0)[:, ::-1]  # descending message order -> ascending powers
        out.append((float(T), c))
        shift += n
    assert shift == len(msg["coef_x"]) == len(msg["coef_y"]) == len(msg["coef_z"])
    return out


def eval_poly(c, tau, deriv=0):
    p = np.zeros(3)
    for j in range(deriv, c.shape[1]):
        k = math.factorial(j) / math.factorial(j - deriv)
        p += k * c[:, j] * (tau ** (j - deriv))
    return p


def sample(segs, n_per_seg=5000):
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


def evaluate(task):
    cfg = TASKS[task]
    res = os.environ.get("R0_RESULT_DIR") or os.path.join(ROOT, "results", "original", cfg["dir"])
    body_msg = load_yaml(os.path.join(res, "trajectory.yaml"))
    arm_msg = load_yaml(os.path.join(res, "trajectory_arm.yaml"))
    bsegs = segments(body_msg)
    asegs = segments(arm_msg)
    if [s[0] for s in bsegs] != [s[0] for s in asegs]:
        raise RuntimeError("body and arm segment durations differ")

    bs = sample(bsegs)
    as_ = sample(asegs)

    knot_err_p, knot_err_v, knot_err_a = [], [], []
    for k in range(len(bsegs) - 1):
        for d in (0, 1, 2):
            e = np.linalg.norm(eval_poly(bsegs[k][1], 1.0, d) / (bsegs[k][0] ** d)
                               - eval_poly(bsegs[k + 1][1], 0.0, d) / (bsegs[k + 1][0] ** d))
            (knot_err_p if d == 0 else knot_err_v if d == 1 else knot_err_a).append(float(e))

    p = bs[:, 3:6]
    v = bs[:, 6:9]
    a = bs[:, 9:12]
    j = bs[:, 12:15]
    vnorm = np.linalg.norm(v, axis=1)
    anorm = np.linalg.norm(a, axis=1)
    jnorm = np.linalg.norm(j, axis=1)

    Rs, thrust = [], []
    for ai in a:
        R, tn = flat_attitude(ai, 0.0)
        Rs.append(R)
        thrust.append(tn)
    Rs = np.array(Rs)
    thrust = np.array(thrust)
    eul = np.array([euler_from_R(R) for R in Rs])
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
    omegas = np.array(omegas)
    wnorm = np.linalg.norm(omegas, axis=1)

    pa = as_[:, 3:6]
    va = as_[:, 6:9]
    aanorm = np.linalg.norm(as_[:, 9:12], axis=1)
    vanorm = np.linalg.norm(va, axis=1)
    ee = np.array([p[i] + Rs[i] @ pa[i] for i in range(len(p))])

    task_start = np.array(cfg["start"])
    task_end = np.array(cfg["end"])
    task_object = np.array(cfg["object"])
    ee_dist = np.linalg.norm(ee - task_object, axis=1)
    i_near = int(np.argmin(ee_dist))

    out = {
        "source": {
            "task": task,
            "body_trajectory_yaml": os.path.join(res, "trajectory.yaml"),
            "arm_trajectory_yaml": os.path.join(res, "trajectory_arm.yaml"),
            "body_segments": len(bsegs),
            "arm_segments": len(asegs),
            "time": [s[0] for s in bsegs],
            "total_duration_s": float(sum(s[0] for s in bsegs)),
            "constraint_source": cfg["note"],
        },
        "task_endpoint_check": {
            "start_error_m": float(np.linalg.norm(p[0] - task_start)),
            "end_error_m": float(np.linalg.norm(p[-1] - task_end)),
            "object_position_m": task_object.tolist(),
            "nearest_ee_object_distance_m": float(ee_dist[i_near]),
            "nearest_ee_object_time_s": float(bs[i_near, 1]),
        },
        "endpoints": {
            "body_start": p[0].tolist(),
            "body_end": p[-1].tolist(),
            "arm_start": pa[0].tolist(),
            "arm_end": pa[-1].tolist(),
            "ee_start": ee[0].tolist(),
            "ee_end": ee[-1].tolist(),
        },
        "continuity": {
            "max_knot_position_gap_m": max(knot_err_p),
            "max_knot_velocity_gap_mps": max(knot_err_v),
            "max_knot_acceleration_gap_mps2": max(knot_err_a),
        },
        "body": {
            "max_velocity_mps": float(vnorm.max()),
            "max_velocity_time_s": float(bs[vnorm.argmax(), 1]),
            "max_acceleration_mps2": float(anorm.max()),
            "max_acceleration_time_s": float(bs[anorm.argmax(), 1]),
            "max_jerk_mps3": float(jnorm.max()),
            "max_jerk_time_s": float(bs[jnorm.argmax(), 1]),
            "max_thrust_acc_mps2": float(thrust.max()),
            "min_thrust_acc_mps2": float(thrust.min()),
            "max_body_rate_radps": float(wnorm.max()),
            "max_body_rate_time_s": float(bs[wnorm.argmax(), 1]),
            "max_abs_roll_deg": float(np.degrees(np.abs(eul[:, 0])).max()),
            "max_abs_pitch_deg": float(np.degrees(np.abs(eul[:, 1])).max()),
            "max_abs_yaw_deg": float(np.degrees(np.abs(eul[:, 2])).max()),
            "min_z_m": float(p[:, 2].min()),
            "max_z_m": float(p[:, 2].max()),
        },
        "arm": {
            "max_velocity_mps": float(vanorm.max()),
            "max_velocity_time_s": float(as_[vanorm.argmax(), 1]),
            "max_acceleration_mps2": float(aanorm.max()),
            "max_acceleration_time_s": float(as_[aanorm.argmax(), 1]),
            "min_z_m": float(pa[:, 2].min()),
            "max_z_m": float(pa[:, 2].max()),
        },
        "constraints": {
            "VelMax": cfg["vel_max"],
            "ThrustAccMin": cfg["thrust_min"],
            "ThrustAccMax": cfg["thrust_max"],
            "BodyRateMax": cfg["body_rate_max"],
            "ArmVelMax": cfg["arm_vel_max"],
            "body_velocity_ok": bool(vnorm.max() <= cfg["vel_max"] + 1e-9),
            "thrust_acc_ok": bool(thrust.min() >= cfg["thrust_min"] - 1e-9
                                  and thrust.max() <= cfg["thrust_max"] + 1e-9),
            "body_rate_ok": bool(wnorm.max() <= cfg["body_rate_max"] + 1e-9),
            "arm_velocity_ok": bool(vanorm.max() <= cfg["arm_vel_max"] + 1e-9),
        },
    }

    with open(os.path.join(OUT, "%s_metrics.json" % task), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    header = ("segment,t,tau,px,py,pz,vx,vy,vz,ax,ay,az,jx,jy,jz,"
              "arm_x,arm_y,arm_z,arm_vx,arm_vy,arm_vz,arm_ax,arm_ay,arm_az,"
              "ee_x,ee_y,ee_z,thrust_norm,body_rate_norm,roll_deg,pitch_deg,yaw_deg")
    arr = np.column_stack([bs[:, 0], bs[:, 1], bs[:, 2], p, v, a, j,
                           pa, va, as_[:, 9:12], ee, thrust, wnorm, np.degrees(eul)])
    np.savetxt(os.path.join(OUT, "%s_timeseries.csv" % task), arr, delimiter=",",
               header=header, comments="", fmt="%.12g")
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in TASKS:
        print("usage: eval_task_traj.py [%s]" % "|".join(TASKS), file=sys.stderr)
        sys.exit(2)
    evaluate(sys.argv[1])
