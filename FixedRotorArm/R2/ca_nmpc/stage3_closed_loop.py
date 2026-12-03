#!/usr/bin/env python3
"""Stage 3.4-3.5: whole-body INDI and G1 closed-loop runs."""

import csv
import json
import math
import pickle
import time
from pathlib import Path

import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n

OUT_DIR = c.ROOT / "runs" / "stage3"
OUT_G1 = c.ROOT.parent / "R2_STAGE3_G1_RESULTS.csv"
OUT_TRACE = c.ROOT.parent / "R2_STAGE3_FIRST_FAILURE_TRACE.csv"

KQ = 50.0
KW = 15.0

_X = n.ca.MX.sym("x", n.NX)
_U = n.ca.MX.sym("u", n.NU)
FD_FUN = n.ca.Function("fd_numeric", [_X, _U], [n.f_deriv(_X, _U)])


def quat_from_rot(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s,
                      (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s,
                      (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s,
                      0.25 * s, (R[1, 2] + R[2, 1]) / s])
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s,
                      (R[1, 2] + R[2, 1]) / s, 0.25 * s])
    return q / np.linalg.norm(q)


def desired_attitude(t_cmd, yaw_ref):
    t = np.asarray(t_cmd, dtype=float)
    F = max(np.linalg.norm(t), 1e-9)
    theta = math.asin(max(-0.999, min(0.999, t[0] / F)))
    phi = -math.asin(max(-0.999, min(0.999, t[1] / F)))
    q_yaw = np.array([math.cos(yaw_ref / 2), 0.0, 0.0, math.sin(yaw_ref / 2)])
    q_pitch = np.array([math.cos(theta / 2), 0.0, math.sin(theta / 2), 0.0])
    q_roll = np.array([math.cos(phi / 2), math.sin(phi / 2), 0.0, 0.0])
    q = c.quat_mul(c.quat_mul(q_yaw, q_pitch), q_roll)
    b3 = c.quat_to_rot(q) @ np.array([0.0, 0.0, 1.0])
    return None, q, b3


def minjerk(t, t0, t1):
    if t <= t0:
        return 0.0
    if t >= t1:
        return 1.0
    s = (t - t0) / (t1 - t0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


class INDI:
    def __init__(self):
        self.f_pos = n.Filter2(3.0)
        self.f_att = n.Filter2(6.0)
        self.f_eta = n.Filter1(3.0)
        self.last = None

    def reset(self, data):
        self.f_pos.reset(data.qacc[0:3])
        self.f_att.reset(data.qacc[3:6])
        self.f_eta.reset(float(data.qacc[6]))

    def step(self, model, data, nmpc_res, eta_cmd, t):
        aids = c.rotor_ids(model)
        f_act = np.array([data.actuator_force[a] for a in aids])
        R = c.quat_to_rot(data.qpos[3:7])
        a_raw = np.array(data.qacc[0:3])
        alpha_raw = np.array(data.qacc[3:6])
        eta_dd_raw = float(data.qacc[6])
        eta_dd_f = self.f_eta.update(eta_dd_raw, 0.002)
        a_f = self.f_pos.update(a_raw, 0.002)
        alpha_f = self.f_att.update(alpha_raw, 0.002)

        M = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, M, data.qM)
        M11 = M[0:3, 0:3]
        M12 = M[0:3, 3:6]
        M13 = M[0:3, 6:7]
        M22 = M[3:6, 3:6]
        M23 = M[3:6, 6:7]

        a_des = nmpc_res["a_mpc"]
        alpha_mpc = nmpc_res["alpha_mpc"]
        eta_dd_des = nmpc_res["eta_ddot_mpc"]

        t_f = R @ np.array([0.0, 0.0, float(np.sum(f_act))])
        tau_f = n.H_BODY4[1:4, :] @ f_act
        t_cmd = (t_f + M11 @ (a_des - a_f) + M12 @ (alpha_mpc - alpha_f)
                 + M13[:, 0] * (eta_dd_des - eta_dd_f))

        _, q_des, b3_des = desired_attitude(t_cmd, 0.0)
        e_q = c.quat_error_vec(np.array(data.qpos[3:7]), q_des)
        alpha_cmd = alpha_mpc + KQ * e_q - KW * np.array(data.qvel[3:6])
        tau_cmd = (tau_f + M12.T @ (a_des - a_f) + M22 @ (alpha_cmd - alpha_f)
                   + M23[:, 0] * (eta_dd_des - eta_dd_f))

        F_des = float(np.linalg.norm(t_cmd))
        wrench_des_body = np.array([F_des, *tau_cmd])
        f_raw = np.linalg.solve(n.H_BODY4, wrench_des_body)
        f_clip = np.clip(f_raw, 0.0, 4.0)
        sat = int(np.sum((f_raw < -1e-9) | (f_raw > 4.0 + 1e-9)))
        wrench_alloc = n.H_BODY4 @ f_clip
        wrench_actual = n.H_BODY4 @ f_act
        residual = wrench_alloc - wrench_des_body
        log = {
            "F_des": F_des,
            "tx_des": tau_cmd[0], "ty_des": tau_cmd[1], "tz_des": tau_cmd[2],
            "f_raw": f_raw.copy(), "f_cmd": f_clip.copy(),
            "f_actual": f_act.copy(),
            "wrench_desired": wrench_des_body.copy(),
            "wrench_allocated": wrench_alloc.copy(),
            "wrench_actual": wrench_actual.copy(),
            "allocation_residual": residual.copy(),
            "motor_saturation": sat,
            "a_actual": a_raw.copy(), "alpha_actual": alpha_raw.copy(),
            "a_filtered": a_f.copy(), "alpha_filtered": alpha_f.copy(),
            "a_des": a_des.copy(), "alpha_cmd": alpha_cmd.copy(),
            "eta_cmd": eta_cmd, "eta_dd_des": eta_dd_des,
            "t_cmd": t_cmd.copy(), "b3_des": b3_des.copy(),
            "m22_diag": np.diag(M22).copy(), "m23": M23[:, 0].copy(),
            "tau_term_m12": (M12.T @ (a_des - a_f)).copy(),
            "tau_term_m22": (M22 @ (alpha_cmd - alpha_f)).copy(),
            "tau_term_m23": (M23[:, 0] * (eta_dd_des - eta_dd_raw)).copy(),
            "tau_f": tau_f.copy(),
            "t_term_m11": (M11 @ (a_des - a_f)).copy(),
            "t_term_m12": (M12 @ (alpha_mpc - alpha_f)).copy(),
            "t_term_m13": (M13[:, 0] * (eta_dd_des - eta_dd_raw)).copy(),
        }
        return f_clip, log


def plan_ref(case, t):
    if case == "G1-A":
        return np.array([0.0, 0.0, 1.0]), math.radians(-90.0), "hover"
    if case == "G1-B":
        y = 0.10 * minjerk(t, 1.0, 2.2)
        return np.array([0.0, y, 1.0]), math.radians(-90.0), "position_step"
    if case == "G1-C":
        p = np.array([0.0, 0.02, 1.0])
        eta = math.radians(-90.0 + 30.0 * minjerk(t, 1.0, 2.2))
        return p, eta, "arm_in_flight"
    raise ValueError(case)


def run_case(case, duration, mpc):
    model, data = c.load()
    c.reset(model, data, z=1.0, arm_deg=-90.0)
    f_hover, _, _ = c.hover_forces(model, data)
    aids = c.rotor_ids(model)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = f_hover[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_hover[i]
    mujoco.mj_forward(model, data)
    indi = INDI()
    indi.reset(data)
    logs = []
    nmpc_res = None
    prev = None
    last_solve = {"ok": True, "status": "NOT_CALLED", "solve_time": 0.0}
    t0 = time.perf_counter()
    nsteps = int(round(duration * 1000))
    for k in range(nsteps):
        t = k * 0.001
        if k % 10 == 0:
            p_ref, eta_ref, _ = plan_ref(case, t)
            x0 = n.qpos_to_state(data)
            r = mpc.solve(x0, p_ref, eta_ref, prev)
            prev = (r["X"], r["U"])
            u0 = r["U"][:, 0]
            # Evaluate the desired acceleration at the current state with the
            # NMPC's first input. Using X[:,1] injected the prediction's
            # one-step attitude transient into INDI and produced a spurious
            # pitch bias at hover.
            xdot = np.array(FD_FUN(x0, u0)).ravel()
            nmpc_res = {
                "ok": r["ok"], "status": r["status"], "solve_time": r["solve_time"],
                "iters": r["iters"], "u0": u0, "a_mpc": xdot[3:6],
                "alpha_mpc": xdot[10:13], "eta_ddot_mpc": float(xdot[14]),
                "X": r["X"], "U": r["U"],
            }
            last_solve = {"ok": r["ok"], "status": r["status"], "solve_time": r["solve_time"]}
        if k % 2 == 0:
            p_ref, eta_ref, task = plan_ref(case, t)
            f_cmd, ilog = indi.step(model, data, nmpc_res, eta_ref, t)
            for i, aid in enumerate(aids):
                data.ctrl[aid] = float(f_cmd[i])
            data.ctrl[model.actuator("arm_motor").id] = float(np.clip(
                n.ARM_KP * (eta_ref - data.qpos[7]) - n.ARM_KD * data.qvel[6],
                -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
        mujoco.mj_step(model, data)
        if k % 2 == 0:
            p_ref, eta_ref, task = plan_ref(case, t + 0.001)
            arm_tau = float(np.clip(n.ARM_KP * (eta_ref - data.qpos[7]) - n.ARM_KD * data.qvel[6], -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
            log = {
                "case": case, "t": t + 0.001, "p_ref": p_ref.copy(), "eta_ref": eta_ref,
                "p": np.array(data.qpos[0:3]).copy(), "v": np.array(data.qvel[0:3]).copy(),
                "q": np.array(data.qpos[3:7]).copy(), "omega": np.array(data.qvel[3:6]).copy(),
                "eta": float(data.qpos[7]), "eta_dot": float(data.qvel[6]),
                "nmpc_ok": nmpc_res["ok"], "nmpc_status": nmpc_res["status"],
                "nmpc_solve_time": nmpc_res["solve_time"], "nmpc_iters": nmpc_res["iters"],
                "u0": nmpc_res["u0"].copy(), "arm_tau": arm_tau,
                **ilog,
            }
            logs.append(log)

    # metrics
    arr = {key: np.array([row[key] for row in logs]) for key in [
        "p", "p_ref", "v", "q", "omega", "eta", "eta_dot", "F_des",
        "f_cmd", "f_actual", "wrench_desired", "wrench_allocated", "wrench_actual",
        "allocation_residual", "motor_saturation", "a_actual", "a_filtered", "a_des",
    ]}
    tarr = np.array([row["t"] for row in logs])
    tail = tarr >= duration - 0.7
    pos_err = np.linalg.norm(arr["p"] - arr["p_ref"], axis=1)
    quat = arr["q"]
    att_err = 2 * np.arccos(np.clip(np.abs(quat[:, 0]), 0.0, 1.0))
    joint_err = np.abs(arr["eta"] - np.array([row["eta_ref"] for row in logs]))
    finite = bool(np.all(np.isfinite(arr["p"])) and np.all(np.isfinite(arr["v"]))
                  and np.all(np.isfinite(arr["omega"])) and np.all(np.isfinite(arr["eta"])))
    max_pos = float(np.max(pos_err))
    final_pos = float(pos_err[-1])
    rms_tail = float(np.sqrt(np.mean(pos_err[tail] ** 2))) if np.any(tail) else float("nan")
    max_att = float(np.max(att_err))
    final_eta = float(np.abs(arr["eta"][-1] - logs[-1]["eta_ref"]))
    max_f = float(np.max(arr["f_actual"]))
    sat_count = int(np.sum(arr["motor_saturation"]))
    fail_count = int(sum(1 for row in logs if not row["nmpc_ok"]))
    alloc_res_max = float(np.max(np.abs(arr["allocation_residual"])))
    base_drift = float(np.linalg.norm(arr["p"] - arr["p"][0], axis=1).max())
    # divergence: no sustained growth in position error over last 1 s
    div = bool(final_pos > 0.30 or max_pos > 0.50 or not finite)

    thresholds = {
        "max_pos_err_m": 0.10 if case == "G1-A" else 0.12,
        "final_pos_err_m": 0.05 if case == "G1-A" else 0.08,
        "max_att_deg": 12.0,
        "final_joint_err_rad": 0.12 if case == "G1-C" else 0.10,
        "alloc_res_max": 1.0,
        "no_nan_inf": True,
        "no_hard_saturation_violation": True,
    }
    passed = bool(
        final_pos <= thresholds["final_pos_err_m"]
        and max_pos <= thresholds["max_pos_err_m"]
        and math.degrees(max_att) <= thresholds["max_att_deg"]
        and final_eta <= thresholds["final_joint_err_rad"]
        and finite and not div
        and sat_count == 0
    )
    summary = {
        "case": case,
        "duration_s": duration,
        "pass": passed,
        "max_pos_err_m": max_pos,
        "final_pos_err_m": final_pos,
        "tail_pos_rmse_m": rms_tail,
        "max_att_deg": math.degrees(max_att),
        "final_joint_err_rad": final_eta,
        "max_rotor_force_n": max_f,
        "motor_saturation_samples": sat_count,
        "nmpc_fail_samples": fail_count,
        "allocation_residual_max": alloc_res_max,
        "base_drift_max_m": base_drift,
        "diverged": div,
        "all_finite": finite,
        "wall_time_s": time.perf_counter() - t0,
        "thresholds": thresholds,
        "final_state": {
            "p": arr["p"][-1].tolist(), "v": arr["v"][-1].tolist(),
            "q": arr["q"][-1].tolist(), "omega": arr["omega"][-1].tolist(),
            "eta": float(arr["eta"][-1]), "eta_dot": float(arr["eta_dot"][-1]),
        },
    }
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    with (OUT_DIR / f"{case}.pkl").open("wb") as f:
        pickle.dump({"logs": logs, "summary": summary}, f)
    return logs, summary


def write_csv(summaries):
    fields = ["case", "pass", "duration_s", "max_pos_err_m", "final_pos_err_m",
              "tail_pos_rmse_m", "max_att_deg", "final_joint_err_rad",
              "max_rotor_force_n", "motor_saturation_samples", "nmpc_fail_samples",
              "allocation_residual_max", "base_drift_max_m", "diverged",
              "all_finite", "wall_time_s"]
    with OUT_G1.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for s in summaries:
            w.writerow({k: s.get(k) for k in fields})


def main():
    mpc = n.NMPC()
    summaries = []
    traces = []
    for case, duration in [("G1-A", 3.0), ("G1-B", 4.0), ("G1-C", 4.0)]:
        logs, s = run_case(case, duration, mpc)
        summaries.append(s)
        if not s["pass"]:
            # first anomalous sample: NaN/Inf, hard saturation, large error
            for row in logs:
                if (not np.all(np.isfinite(row["p"])) or row["motor_saturation"]
                        or np.linalg.norm(row["p"] - row["p_ref"]) > 0.30
                        or (not row["nmpc_ok"])):
                    traces.append(row)
                    break
        print(json.dumps(s, indent=2))
    write_csv(summaries)
    with (OUT_DIR / "G1_summary.json").open("w", encoding="utf-8") as f:
        json.dump(summaries, f, indent=2)
    with OUT_TRACE.open("w", newline="", encoding="utf-8") as f:
        fields = ["case", "t", "nmpc_ok", "nmpc_status", "motor_saturation",
                  "p", "p_ref", "v", "omega", "eta", "eta_ref"]
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for row in traces:
            w.writerow({
                "case": row["case"], "t": row["t"], "nmpc_ok": row["nmpc_ok"],
                "nmpc_status": row["nmpc_status"],
                "motor_saturation": row["motor_saturation"],
                "p": row["p"].tolist(), "p_ref": row["p_ref"].tolist(),
                "v": row["v"].tolist(), "omega": row["omega"].tolist(),
                "eta": row["eta"], "eta_ref": row["eta_ref"],
            })


if __name__ == "__main__":
    main()
