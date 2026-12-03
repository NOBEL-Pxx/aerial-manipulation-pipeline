#!/usr/bin/env python3
"""Stage 3.6: G2 contact-aware NMPC + INDI, 1 N normal-force task.

Controller external force comes from Eq (11), not MuJoCo contact truth.
MuJoCo contact forces are used only for logging/metrics.
"""

import csv
import hashlib
import json
import math
import pickle
import time
from pathlib import Path

import casadi as ca
import mujoco
import numpy as np

import stage3_common as c
import stage3_nmpc as n

OUT_DIR = c.ROOT / "runs" / "stage3"
OUT_PKL = OUT_DIR / "G2.pkl"
OUT_CSV = c.ROOT.parent / "R2_STAGE3_G2_RESULTS.csv"
OUT_FORCE_CSV = c.ROOT.parent / "R2_STAGE3_G2_FORCE_TRACE.csv"
OUT_JSON = c.ROOT.parent / "R2_STAGE3_G2_SUMMARY.json"

# Frozen engineering scenario (paper gives no explicit timing trace).
SURFACE_P = np.array([0.30, 0.0, 1.0])
E_N = np.array([-1.0, 0.0, 0.0])  # outward normal, from wall into free space
KP_C = 2.0                        # Table I value, treated as N/m
W_T = 0.02
F_REF = 1.0
T_END = 20.0
CONTACT_X = 0.0356                # nominal 0.6 mm penetration at 1 N
APPROACH_X = 0.0350               # stop at the surface; force ramp creates contact
BASE_Y = 0.0
BASE_Z = 1.0

KQ = 50.0
KW = 15.0


def smoothstep(u):
    u = min(1.0, max(0.0, float(u)))
    return u * u * (3.0 - 2.0 * u)


def n_minjerk(t, t0, t1):
    if t <= t0:
        return 0.0
    if t >= t1:
        return 1.0
    s = (t - t0) / (t1 - t0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def base_ref(t):
    if t < 4.0:
        return 0.0
    if t < 10.0:
        s = n_minjerk(t, 4.0, 10.0)
        return APPROACH_X * s
    if t < 15.0:
        return APPROACH_X
    if t < 18.0:
        s = n_minjerk(t, 15.0, 18.0)
        return APPROACH_X * (1.0 - s)
    return 0.0


def force_ref(t):
    if t < 10.0:
        return 0.0
    if t < 11.5:
        return F_REF * n_minjerk(t, 10.0, 11.5)
    if t < 14.0:
        return F_REF
    if t < 15.0:
        return F_REF * (1.0 - n_minjerk(t, 14.0, 15.0))
    return 0.0


def contact_activation(pe_ref):
    d = float(np.dot(SURFACE_P - pe_ref, E_N))
    return smoothstep((d + W_T) / W_T)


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


def pe_ref_from_base(pb, eta):
    return np.asarray(pb) + np.array([0.05 + 0.205 * math.cos(eta), 0.0,
                                      -0.205 * math.sin(eta)])


_X = ca.MX.sym("x", n.NX)
_U = ca.MX.sym("u", n.NU)
_FN = ca.MX.sym("fn")
_FR = ca.MX.sym("fr")
_IC = ca.MX.sym("ic")


def f_deriv_contact(x, u, fn_hat, f_ref, i_c):
    p = x[0:3]
    v = x[3:6]
    q = x[6:10]
    omega = x[10:13]
    eta = x[13]
    eta_dot = x[14]
    f = u[0:4]
    eta_cmd = u[4]
    R = n.rot_sym(q)
    fz = ca.sum1(f)
    thrust_w = R @ ca.vertcat(0.0, 0.0, fz)
    f_contact = i_c * f_ref * ca.DM(E_N)
    a = (thrust_w + f_contact + ca.vertcat(0.0, 0.0, -n.M_TOTAL * n.G)) / n.M_TOTAL
    tau_b = n.H_BODY4[1:4, :] @ f
    tau = tau_b - ca.cross(omega, n.I_B @ omega)
    alpha = ca.solve(n.I_B, tau)
    B = ca.vertcat(
        ca.horzcat(-q[1], -q[2], -q[3]),
        ca.horzcat(q[0], -q[3], q[2]),
        ca.horzcat(q[3], q[0], -q[1]),
        ca.horzcat(-q[2], q[1], q[0]),
    )
    qdot = 0.5 * (B @ omega)
    eta_ddot = n.ARM_KP * (eta_cmd - eta) - n.ARM_KD * eta_dot
    return ca.vertcat(v, a, qdot, alpha, eta_dot, eta_ddot)


FD_C = ca.Function("fd_contact", [_X, _U, _FN, _FR, _IC],
                   [f_deriv_contact(_X, _U, _FN, _FR, _IC)])


def rk4_contact(x, u, fn_hat, f_ref, i_c):
    k1 = f_deriv_contact(x, u, fn_hat, f_ref, i_c)
    k2 = f_deriv_contact(x + n.DT / 2 * k1, u, fn_hat, f_ref, i_c)
    k3 = f_deriv_contact(x + n.DT / 2 * k2, u, fn_hat, f_ref, i_c)
    k4 = f_deriv_contact(x + n.DT * k3, u, fn_hat, f_ref, i_c)
    return x + n.DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


class ContactNMPC:
    def __init__(self, use_ee=False, q_eta=10.0):
        self.use_ee = use_ee
        self.q_eta = q_eta
        self.opti = ca.Opti()
        self.X = self.opti.variable(n.NX, n.N + 1)
        self.U = self.opti.variable(n.NU, n.N)
        self.x0p = self.opti.parameter(n.NX)
        self.pref = self.opti.parameter(3)
        self.etaref = self.opti.parameter(1)
        self.fnhat = self.opti.parameter(1)
        self.fref = self.opti.parameter(1)
        self.qref = np.array([1.0, 0.0, 0.0, 0.0])

        self.icp = self.opti.parameter(n.N + 1)
        self.opti.subject_to(self.X[:, 0] == self.x0p)
        for k in range(n.N):
            self.opti.subject_to(self.X[:, k + 1] == rk4_contact(
                self.X[:, k], self.U[:, k], self.fnhat, self.fref,
                self.icp[k]))
            self.opti.subject_to(self.opti.bounded(n.F_MIN, self.U[0:4, k], n.F_MAX))
            self.opti.subject_to(self.opti.bounded(n.ETA_MIN, self.U[4, k], n.ETA_MAX))
            self.opti.subject_to(self.opti.bounded(-0.0873, self.U[4, k], 0.0873))

        Qp = np.diag([0.2, 0.2, 0.5])
        QpE = 200.0 * np.eye(3)
        QnE = 200.0 * np.eye(3)
        Qq = np.diag([0.5, 0.5, 100.0])
        Qv = np.eye(3)
        Qw = np.eye(3)
        Qe = np.array([[self.q_eta]])
        Qed = np.array([[1.0]])
        Qf = 2.0
        Qu = np.diag([0.6, 0.6, 0.6, 0.6, 0.1])
        cost = 0
        for k in range(n.N + 1):
            e_p = self.X[0:3, k] - self.pref
            pe = (self.X[0:3, k] + n.rot_sym(self.X[6:10, k])
                  @ n.r_ee_sym(self.X[13, k]))
            pe_r = (self.pref + n.r_ee_sym(self.etaref))
            e_ee = pe - pe_r
            e_n = n.ee_axis_sym(self.X[13, k]) - n.ee_axis_sym(self.etaref)
            e_q = n.qerr_sym(self.X[6:10, k], self.qref)
            e_v = self.X[3:6, k]
            e_w = self.X[10:13, k]
            e_eta = self.X[13, k] - self.etaref
            e_etad = self.X[14, k]
            dpen = ca.dot(ca.DM(SURFACE_P) - pe, ca.DM(E_N))
            f_cost = ca.fmax(0.0, self.icp[k] * self.fnhat + KP_C * dpen)
            w = 1.0 if k < n.N else 10.0
            stage = (ca.dot(e_p, Qp @ e_p) + ca.dot(e_q, Qq @ e_q)
                     + ca.dot(e_v, Qv @ e_v) + ca.dot(e_w, Qw @ e_w)
                     + Qe[0, 0] * e_eta ** 2 + Qed[0, 0] * e_etad ** 2
                     + Qf * (f_cost - self.fref) ** 2)
            if self.use_ee:
                stage += ca.dot(e_ee, QpE @ e_ee) + ca.dot(e_n, QnE @ e_n)
            cost += w * stage
        for k in range(n.N):
            cost += ca.dot(self.U[:, k], Qu @ self.U[:, k])
        self.opti.minimize(cost)
        opts = {
            "ipopt": {
                "max_iter": 40,
                "print_level": 0,
                "tol": 1e-4,
                "acceptable_tol": 1e-3,
                "warm_start_init_point": "yes",
            },
            "print_time": False,
        }
        self.opti.solver("ipopt", opts)

    def solve(self, x0, p_ref, eta_ref, fn_hat, f_ref, i_c, prev=None):
        self.opti.set_value(self.x0p, x0)
        self.opti.set_value(self.pref, p_ref)
        self.opti.set_value(self.etaref, eta_ref)
        self.opti.set_value(self.fnhat, max(0.0, float(fn_hat)))
        self.opti.set_value(self.fref, float(f_ref))
        self.opti.set_value(self.icp, np.full(n.N + 1, float(i_c)))
        if prev is None:
            X0 = np.tile(x0.reshape(-1, 1), (1, n.N + 1))
            U0 = np.tile(np.array([c.MASS_TOTAL * n.G / 4.0] * 4 + [eta_ref]), (n.N, 1)).T
        else:
            X0, U0 = prev
        self.opti.set_initial(self.X, X0)
        self.opti.set_initial(self.U, U0)
        t0 = time.perf_counter()
        try:
            sol = self.opti.solve()
            status = str(sol.stats().get("return_status", "UNKNOWN"))
            ok = status in ("Solve_Succeeded", "Solved_To_Acceptable_Level")
            Xs = np.array(sol.value(self.X))
            Us = np.array(sol.value(self.U))
            cost = float(sol.value(self.opti.f))
            iters = int(sol.stats().get("iter_count", 0))
        except Exception as exc:
            status = "FAILED: " + str(exc).splitlines()[0]
            ok = False
            try:
                Xs = np.array(self.opti.debug.value(self.X))
                Us = np.array(self.opti.debug.value(self.U))
                cost = float("nan")
            except Exception:
                Xs, Us = X0, U0
                cost = float("nan")
            iters = 0
        return {"ok": ok, "status": status, "X": Xs, "U": Us, "cost": cost,
                "iters": iters, "solve_time": time.perf_counter() - t0}


class ContactINDI:
    """Same Eq (16)/(17) structure as Stage 3 INDI, but a_des comes from the
    contact-aware NMPC prediction instead of the contact-free derivative."""
    def __init__(self):
        self.f_pos = n.Filter2(3.0)
        self.f_att = n.Filter2(6.0)
        self.f_eta = n.Filter1(3.0)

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
        }
        return f_clip, log


class ForceEstimator:
    """Paper Eq (11), using filtered specific force, not contact truth."""
    def __init__(self):
        self.filter = n.Filter2(3.0)
        self.init = False

    def reset(self, model, data):
        R = c.quat_to_rot(data.qpos[3:7])
        f_act = np.array([data.actuator_force[a] for a in c.rotor_ids(model)])
        a_spec_b = R.T @ (np.array(data.qacc[0:3]) - np.array([0.0, 0.0, -n.G]))
        ext_b = n.M_TOTAL * a_spec_b - np.array([0.0, 0.0, float(np.sum(f_act))])
        self.filter.reset(R @ ext_b)
        self.init = True

    def update(self, model, data, dt):
        R = c.quat_to_rot(data.qpos[3:7])
        f_act = np.array([data.actuator_force[a] for a in c.rotor_ids(model)])
        a_spec_b = R.T @ (np.array(data.qacc[0:3]) - np.array([0.0, 0.0, -n.G]))
        a_spec_f = self.filter.update(a_spec_b, dt)
        ext_b = n.M_TOTAL * a_spec_f - np.array([0.0, 0.0, float(np.sum(f_act))])
        f_ext = R @ ext_b
        return f_ext, float(np.dot(f_ext, E_N))


def true_contact_force(model, data):
    wall = model.geom("wall").id
    total = 0.0
    last_pos = None
    for i in range(data.ncon):
        con = data.contact[i]
        if con.geom1 == wall or con.geom2 == wall:
            six = np.zeros(6)
            mujoco.mj_contactForce(model, data, i, six)
            total += max(0.0, float(six[0]))
            last_pos = np.array(con.pos).copy()
    return total, last_pos


def quat_att_deg(q):
    return math.degrees(2 * math.acos(min(1.0, max(0.0, abs(float(q[0])))) ))


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run():
    model, data = c.load()
    c.reset(model, data, z=BASE_Z, arm_deg=0.0)
    f_hover, _, _ = c.hover_forces(model, data)
    aids = c.rotor_ids(model)
    for i, aid in enumerate(aids):
        data.ctrl[aid] = f_hover[i]
        aa = int(model.actuator_actadr[aid])
        if aa >= 0:
            data.act[aa] = f_hover[i]
    mujoco.mj_forward(model, data)

    mpc = ContactNMPC(use_ee=False)
    est = ForceEstimator()
    est.reset(model, data)
    il = ContactINDI()
    il.reset(data)

    logs = []
    prev = None
    nmpc_res = None
    last_solve = {"ok": True, "status": "NOT_CALLED", "solve_time": 0.0}
    t0 = time.perf_counter()
    nsteps = int(round(T_END * 1000))
    consecutive_fail = 0
    for k in range(nsteps):
        t = k * 0.001
        if k % 10 == 0:
            pb = np.array([base_ref(t), BASE_Y, BASE_Z])
            eta_ref = 0.0
            pe_r = pe_ref_from_base(pb, eta_ref)
            i_c = contact_activation(pe_r)
            fref = force_ref(t)
            x0 = n.qpos_to_state(data)
            f_ext, fn_hat_est = est.update(model, data, 0.002)
            r = mpc.solve(x0, pb, eta_ref, max(0.0, fn_hat_est), fref, i_c, prev)
            prev = (r["X"], r["U"])
            u0 = r["U"][:, 0]
            xdot = np.array(FD_C(x0, u0, max(0.0, fn_hat_est), fref, i_c)).ravel()
            nmpc_res = {
                "ok": r["ok"], "status": r["status"], "solve_time": r["solve_time"],
                "iters": r["iters"], "u0": u0, "a_mpc": xdot[3:6],
                "alpha_mpc": xdot[10:13], "eta_ddot_mpc": float(xdot[14]),
                "fn_hat": fn_hat_est, "fref": fref, "i_c": i_c,
            }
            consecutive_fail = 0 if r["ok"] else consecutive_fail + 1
            if k % 1000 == 0:
                print(f"[G2] t={t:.2f}s x={data.qpos[0]:.4f} fn={0.0:.3f} "
                      f"solve={r['solve_time']:.2f}s ok={r['ok']} it={r['iters']} "
                      f"u0={np.round(u0,3)} a_des={np.round(xdot[3:6],3)}", flush=True)
            if consecutive_fail >= 3:
                print(f"[G2] aborting: three consecutive solver failures at t={t:.3f}", flush=True)
                break
        if k % 2 == 0:
            pb = np.array([base_ref(t), BASE_Y, BASE_Z])
            eta_ref = 0.0
            f_cmd, ilog = il.step(model, data, nmpc_res, eta_ref, t)
            for i, aid in enumerate(aids):
                data.ctrl[aid] = float(f_cmd[i])
            data.ctrl[model.actuator("arm_motor").id] = float(np.clip(
                n.ARM_KP * (eta_ref - data.qpos[7]) - n.ARM_KD * data.qvel[6],
                -n.ARM_TAU_MAX, n.ARM_TAU_MAX))
        mujoco.mj_step(model, data)
        if k % 2 == 0:
            pb = np.array([base_ref(t + 0.001), BASE_Y, BASE_Z])
            eta_ref = 0.0
            f_ext, fn_hat_est = est.update(model, data, 0.002)
            fn_true, cpos = true_contact_force(model, data)
            pe = np.array(data.qpos[0:3]) + c.quat_to_rot(data.qpos[3:7]) @ np.array(
                [0.05 + 0.205 * math.cos(data.qpos[7]), 0.0,
                 -0.205 * math.sin(data.qpos[7])])
            log = {
                "t": t + 0.001, "p_ref": pb.copy(), "pe_ref": pe_ref_from_base(pb, eta_ref).copy(),
                "p": np.array(data.qpos[0:3]).copy(), "pe": pe.copy(),
                "v": np.array(data.qvel[0:3]).copy(), "q": np.array(data.qpos[3:7]).copy(),
                "omega": np.array(data.qvel[3:6]).copy(), "eta": float(data.qpos[7]),
                "eta_dot": float(data.qvel[6]),
                "nmpc_ok": nmpc_res["ok"], "nmpc_status": nmpc_res["status"],
                "nmpc_solve_time": nmpc_res["solve_time"], "nmpc_iters": nmpc_res["iters"],
                "u0": nmpc_res["u0"].copy(), "arm_tau": 0.0,
                "fn_true": fn_true, "fn_hat": fn_hat_est, "f_ext": f_ext.copy(),
                "fref": force_ref(t + 0.001), "i_c": contact_activation(pe_ref_from_base(pb, eta_ref)),
                "contact": bool(fn_true > 1e-6),
                "contact_pos": None if cpos is None else cpos.copy(),
                **ilog,
            }
            logs.append(log)

    # metrics
    tarr = np.array([r["t"] for r in logs])
    fn_true = np.array([r["fn_true"] for r in logs])
    fn_hat = np.array([r["fn_hat"] for r in logs])
    pe = np.array([r["pe"] for r in logs])
    pe_ref = np.array([r["pe_ref"] for r in logs])
    att = np.array([quat_att_deg(r["q"]) for r in logs])
    fmax = np.array([np.max(r["f_actual"]) for r in logs])
    mpc_ok = np.array([r["nmpc_ok"] for r in logs])
    contact = np.array([r["contact"] for r in logs])
    fref = np.array([r["fref"] for r in logs])
    contact_mask = (tarr >= 11.5) & (tarr <= 14.0)
    force_err = fn_true - fref
    force_rmse = float(np.sqrt(np.mean(force_err[contact_mask] ** 2)))
    est_err = fn_hat - fn_true
    est_rmse = float(np.sqrt(np.mean(est_err[contact_mask] ** 2)))
    pe_err = np.linalg.norm(pe - pe_ref, axis=1)
    pe_rmse = float(np.sqrt(np.mean(pe_err[contact_mask] ** 2)))
    max_pos = float(np.max(pe_err))
    max_att = float(np.max(att))
    max_f = float(np.max(fmax))
    contact_samples = int(np.sum(contact))
    contact_duration = float(contact_samples * 0.002)
    contact_times = tarr[contact]
    first_contact = float(contact_times[0]) if contact_times.size else None
    last_contact = float(contact_times[-1]) if contact_times.size else None
    # recontact after release: any new contact after 11.0 after 0.2 s clear
    post = tarr >= 15.0
    recontact = 0
    in_contact = False
    for val, tt in zip(contact[post], tarr[post]):
        if val and not in_contact:
            recontact += 1
        in_contact = val
    release_mask = (tarr >= 18.0) & (tarr <= 20.0)
    release_force_max = float(np.max(fn_true[release_mask])) if np.any(release_mask) else float("nan")
    release_contact_samples = int(np.sum(contact[release_mask]))
    finite = bool(np.all(np.isfinite(pe)) and np.all(np.isfinite(fn_true)) and np.all(np.isfinite(fn_hat)))
    div = bool(max_pos > 0.5 or max_att > 60.0 or not finite)
    solver_fail = int(np.sum(~mpc_ok))
    solver_fail_pct = 100.0 * solver_fail / max(1, len(mpc_ok))

    contact_est_pass = bool(est_rmse <= 0.30 and finite and contact_samples > 100)
    force_track_pass = bool(force_rmse <= 0.30 and 0.65 <= float(np.mean(fn_true[contact_mask])) <= 1.35
                           and max_f <= 4.01 and finite)
    release_pass = bool(release_force_max <= 0.05 and release_contact_samples == 0
                        and recontact == 0 and not div)
    full_pass = bool(contact_est_pass and force_track_pass and release_pass
                     and solver_fail_pct < 5.0 and max_att <= 12.0)

    summary = {
        "task": "G2_1N_CONTACT_HOLD_RELEASE",
        "scenario": "frozen engineering scenario; vertical wall x=0.30, arm eta=0",
        "duration_s": T_END,
        "pass": full_pass,
        "CONTACT_ESTIMATION_PASS": contact_est_pass,
        "FORCE_TRACKING_PASS": force_track_pass,
        "CONTACT_RELEASE_PASS": release_pass,
        "FULL_G2_TASK_PASS": full_pass,
        "force_rmse_n": force_rmse,
        "mean_force_n": float(np.mean(fn_true[contact_mask])),
        "estimate_rmse_n": est_rmse,
        "ee_pos_rmse_m": pe_rmse,
        "max_ee_pos_err_m": max_pos,
        "max_att_deg": max_att,
        "max_rotor_force_n": max_f,
        "nmpc_fail_samples": solver_fail,
        "nmpc_fail_pct": solver_fail_pct,
        "contact_duration_s": contact_duration,
        "first_contact_s": first_contact,
        "last_contact_s": last_contact,
        "recontact_after_release": recontact,
        "release_force_max_n": release_force_max,
        "release_contact_samples": release_contact_samples,
        "all_finite": finite,
        "diverged": div,
        "wall_time_s": time.perf_counter() - t0,
        "thresholds": {
            "estimate_rmse_n": 0.30, "force_rmse_n": 0.30,
            "force_mean_n": [0.65, 1.35], "max_att_deg": 12.0,
            "max_rotor_force_n": 4.0, "release_force_max_n": 0.05,
            "nmpc_fail_pct": 5.0,
        },
        "model_sha256": sha256_file(c.MODEL_STAGE3),
        "source_sha256": {
            "stage3_g2.py": sha256_file(Path(__file__)),
            "stage3_nmpc.py": sha256_file(c.ROOT / "stage3_nmpc.py"),
            "stage3_common.py": sha256_file(c.ROOT / "stage3_common.py"),
        },
    }
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    with OUT_PKL.open("wb") as f:
        pickle.dump({"logs": logs, "summary": summary}, f)
    with OUT_JSON.open("w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    with OUT_FORCE_CSV.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["time_s", "fn_true_n", "fn_hat_n", "fref_n", "pe_x_m", "pe_ref_x_m",
                    "att_deg", "contact", "motor_saturation"])
        for r in logs:
            w.writerow([r["t"], r["fn_true"], r["fn_hat"], r["fref"], r["pe"][0],
                        r["pe_ref"][0], quat_att_deg(r["q"]), int(r["contact"]),
                        r["motor_saturation"]])
    return summary


if __name__ == "__main__":
    print(json.dumps(run(), indent=2))
