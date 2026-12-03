#!/usr/bin/env python3
"""Stage 4 independent repair of CA-NMPC: consistent multibody prediction,
first-order rotor actuator prediction, corrected contact normal, consistent EE refs.
Stage 3 files are not modified.
"""
import math
import time

import casadi as ca
import numpy as np

import stage3_common as c
import stage3_nmpc as n

NX = 15
NU = 5
N = 20
DT = 0.05
F_MIN, F_MAX = 0.0, 4.0
TAU_ROTOR = 0.05
ALPHA_LAG = 1.0 - math.exp(-DT / TAU_ROTOR)
# Average fraction of a first-order step over the first NMPC interval.
# Exact integral of (1-exp(-t/tau))/DT from 0 to DT.
FIRST_STEP_FORCE_FRACTION = 1.0 - (TAU_ROTOR / DT) * (1.0 - math.exp(-DT / TAU_ROTOR))
N_CONTACT = np.array([1.0, 0.0, 0.0])  # wall reaction on the robot; wall at x=+0.30, free space x<0.30
KP_C = 2.0


def r_ee_sym(eta):
    return ca.vertcat(0.05 + 0.205 * ca.cos(eta), 0.0, -0.205 * ca.sin(eta))


def dr_ee_sym(eta):
    return ca.vertcat(-0.205 * ca.sin(eta), 0.0, -0.205 * ca.cos(eta))


def ee_axis_sym(eta):
    return ca.vertcat(ca.cos(eta), 0.0, -ca.sin(eta))


def f_deriv4(x, u, f_eff, M6, b6, m13, fn_hat, fref, ic):
    p = x[0:3]
    v = x[3:6]
    q = x[6:10]
    omega = x[10:13]
    eta = x[13]
    eta_dot = x[14]
    f = f_eff
    eta_cmd = u[4]
    R = n.rot_sym(q)
    fz = ca.sum1(f)
    thrust_w = R @ ca.vertcat(0.0, 0.0, fz)
    f_c = ic * fref * ca.DM(N_CONTACT)
    r_w = R @ r_ee_sym(eta)
    tau_c_b = R.T @ ca.cross(r_w, f_c)
    gen6 = ca.vertcat(thrust_w + f_c, n.H_BODY4[1:4, :] @ f + tau_c_b)
    eta_ddot = n.ARM_KP * (eta_cmd - eta) - n.ARM_KD * eta_dot
    acc6 = ca.solve(M6, gen6 - b6 - m13 * eta_ddot)
    a = acc6[0:3]
    alpha = acc6[3:6]
    B = ca.vertcat(
        ca.horzcat(-q[1], -q[2], -q[3]),
        ca.horzcat(q[0], -q[3], q[2]),
        ca.horzcat(q[3], q[0], -q[1]),
        ca.horzcat(-q[2], q[1], q[0]),
    )
    qdot = 0.5 * (B @ omega)
    return ca.vertcat(v, a, qdot, alpha, eta_dot, eta_ddot)


_X4 = ca.MX.sym('x4', n.NX)
_U4 = ca.MX.sym('u4', n.NU)
_F4 = ca.MX.sym('f4', 4)
_M64 = ca.MX.sym('M64', 6, 6)
_B64 = ca.MX.sym('B64', 6)
_M134 = ca.MX.sym('M134', 6)
_FN4 = ca.MX.sym('FN4')
_FR4 = ca.MX.sym('FR4')
_IC4 = ca.MX.sym('IC4')
FD4_FUN = ca.Function('fd4_numeric', [_X4, _U4, _F4, _M64, _B64, _M134, _FN4, _FR4, _IC4],
                      [f_deriv4(_X4, _U4, _F4, _M64, _B64, _M134, _FN4, _FR4, _IC4)])


def rk4_step4(x, u, f_eff, M6, b6, m13, fn_hat, fref, ic):
    k1 = f_deriv4(x, u, f_eff, M6, b6, m13, fn_hat, fref, ic)
    k2 = f_deriv4(x + DT / 2 * k1, u, f_eff, M6, b6, m13, fn_hat, fref, ic)
    k3 = f_deriv4(x + DT / 2 * k2, u, f_eff, M6, b6, m13, fn_hat, fref, ic)
    k4 = f_deriv4(x + DT * k3, u, f_eff, M6, b6, m13, fn_hat, fref, ic)
    return x + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


class NMPC4:
    def __init__(self, use_ee=True):
        self.use_ee = use_ee
        self.opti = ca.Opti()
        self.X = self.opti.variable(NX, N + 1)
        self.U = self.opti.variable(NU, N)
        self.F = self.opti.variable(4, N + 1)
        self.x0p = self.opti.parameter(NX)
        self.pref = self.opti.parameter(3)
        self.qref = self.opti.parameter(4)
        self.etaref = self.opti.parameter(1)
        self.fnhat = self.opti.parameter(1)
        self.fref = self.opti.parameter(1)
        self.icp = self.opti.parameter(N + 1)
        self.M6p = self.opti.parameter(6, 6)
        self.b6p = self.opti.parameter(6)
        self.m13p = self.opti.parameter(6)
        self.fmeas = self.opti.parameter(4)

        self.opti.subject_to(self.X[:, 0] == self.x0p)
        self.opti.subject_to(self.F[:, 0] == self.fmeas)
        for k in range(N):
            self.opti.subject_to(self.F[:, k + 1] == self.F[:, k] + ALPHA_LAG * (self.U[0:4, k] - self.F[:, k]))
            self.opti.subject_to(self.opti.bounded(F_MIN, self.F[:, k], F_MAX))
            # First interval: the force actually applied by the first-order
            # actuator is between the measured force and the first command.
            # Use the exact first-order interval average in both X1 and a_des; later
            # intervals use the state force F[:,k].
            if k == 0:
                f_eff = self.F[:, 0] + FIRST_STEP_FORCE_FRACTION * (self.U[0:4, 0] - self.F[:, 0])
            else:
                f_eff = self.F[:, k]
            self.opti.subject_to(self.X[:, k + 1] == rk4_step4(
                self.X[:, k], self.U[:, k], f_eff, self.M6p, self.b6p, self.m13p,
                self.fnhat, self.fref, self.icp[k]))
            self.opti.subject_to(self.opti.bounded(F_MIN, self.U[0:4, k], F_MAX))
            self.opti.subject_to(self.opti.bounded(n.ETA_MIN, self.U[4, k], n.ETA_MAX))

        Qp = np.diag([0.2, 0.2, 0.5])
        QpE = 200.0 * np.eye(3)
        QnE = 200.0 * np.eye(3)
        Qq = np.diag([0.5, 0.5, 100.0])
        Qv = np.eye(3)
        Qw = np.eye(3)
        Qe = 10.0
        Qed = 1.0
        Qu = np.diag([0.6, 0.6, 0.6, 0.6, 0.1])
        Rref = n.rot_sym(self.qref)
        pe_ref = self.pref + Rref @ r_ee_sym(self.etaref)
        ne_ref = Rref @ ee_axis_sym(self.etaref)
        cost = 0
        for k in range(N + 1):
            R = n.rot_sym(self.X[6:10, k])
            p = self.X[0:3, k]
            e_p = p - self.pref
            pe = p + R @ r_ee_sym(self.X[13, k])
            x_a = R @ ee_axis_sym(self.X[13, k])
            e_ee = pe - pe_ref
            e_n = x_a - ne_ref
            e_q = n.qerr_sym(self.X[6:10, k], self.qref)
            e_v = self.X[3:6, k]
            e_w = self.X[10:13, k]
            e_eta = self.X[13, k] - self.etaref
            e_etad = self.X[14, k]
            dpen = ca.dot(pe - ca.DM(np.array([0.29, 0.0, 1.0])), ca.DM(N_CONTACT))
            f_cost = ca.fmax(0.0, self.icp[k] * self.fnhat + KP_C * dpen)
            w = 1.0 if k < N else 10.0
            stage = (ca.dot(e_p, Qp @ e_p) + ca.dot(e_q, Qq @ e_q)
                     + ca.dot(e_v, Qv @ e_v) + ca.dot(e_w, Qw @ e_w)
                     + Qe * e_eta ** 2 + Qed * e_etad ** 2
                     + 2.0 * (f_cost - self.fref) ** 2)
            if self.use_ee:
                stage += ca.dot(e_ee, QpE @ e_ee) + ca.dot(e_n, QnE @ e_n)
            cost += w * stage
        for k in range(N):
            cost += ca.dot(self.U[:, k], Qu @ self.U[:, k])
        self.opti.minimize(cost)
        opts = {"ipopt": {"max_iter": 60, "print_level": 0, "tol": 1e-4,
                          "acceptable_tol": 1e-3, "warm_start_init_point": "yes"},
                "print_time": False}
        self.opti.solver("ipopt", opts)

    def solve(self, x0, p_ref, q_ref, eta_ref, fn_hat, f_ref, ic, f_meas,
              M6, b6, m13, prev=None):
        self.opti.set_value(self.x0p, x0)
        self.opti.set_value(self.pref, p_ref)
        self.opti.set_value(self.qref, q_ref)
        self.opti.set_value(self.etaref, eta_ref)
        self.opti.set_value(self.fnhat, max(0.0, float(fn_hat)))
        self.opti.set_value(self.fref, float(f_ref))
        self.opti.set_value(self.icp, np.full(N + 1, float(ic)))
        self.opti.set_value(self.M6p, M6)
        self.opti.set_value(self.b6p, b6)
        self.opti.set_value(self.m13p, m13)
        self.opti.set_value(self.fmeas, f_meas)
        if prev is None:
            X0 = np.tile(x0.reshape(-1, 1), (1, N + 1))
            U0 = np.tile(np.array([c.MASS_TOTAL * n.G / 4.0] * 4 + [eta_ref]), (N, 1)).T
            F0 = np.tile(np.array(f_meas).reshape(-1, 1), (1, N + 1))
        else:
            X0, U0, F0 = prev
        self.opti.set_initial(self.X, X0)
        self.opti.set_initial(self.U, U0)
        self.opti.set_initial(self.F, F0)
        t0 = time.perf_counter()
        try:
            sol = self.opti.solve()
            status = str(sol.stats().get("return_status", "UNKNOWN"))
            ok = status in ("Solve_Succeeded", "Solved_To_Acceptable_Level")
            Xs = np.array(sol.value(self.X))
            Us = np.array(sol.value(self.U))
            Fs = np.array(sol.value(self.F))
            cost = float(sol.value(self.opti.f))
            iters = int(sol.stats().get("iter_count", 0))
        except Exception as exc:
            status = "FAILED: " + str(exc).splitlines()[0]
            ok = False
            try:
                Xs = np.array(self.opti.debug.value(self.X))
                Us = np.array(self.opti.debug.value(self.U))
                Fs = np.array(self.opti.debug.value(self.F))
                cost = float("nan")
            except Exception:
                Xs, Us, Fs = X0, U0, F0
                cost = float("nan")
            iters = 0
        # a_des must be the acceleration under the NMPC's own first input
        # u0 with the measured force at the start of the interval.
        # Differentiating X[:,1]-X[:,0] uses F[:,0]=f_meas for the whole
        # first step and therefore injects the current force deficit into
        # INDI as a downward acceleration command (Stage 3 had this bug
        # fixed; Stage 4 must keep it fixed).
        # a_des is the average acceleration of the NMPC's own first step.
        # X1 now uses the same first-interval effective force built from U0,
        # so this no longer ignores the optimizer's rotor commands.
        f_eff0 = f_meas + FIRST_STEP_FORCE_FRACTION * (Us[0:4, 0] - f_meas)
        a_des = (Xs[3:6, 1] - x0[3:6]) / DT
        alpha_des = (Xs[10:13, 1] - x0[10:13]) / DT
        eta_dd_des = float((Xs[14, 1] - x0[14]) / DT)
        xdot = np.array(FD4_FUN(x0, Us[:, 0], f_eff0, M6, b6, m13,
                                float(fn_hat), float(f_ref), float(ic))).ravel()
        return {"ok": ok, "status": status, "X": Xs, "U": Us, "F": Fs,
                "cost": cost, "iters": iters, "solve_time": time.perf_counter() - t0,
                "a_mpc": a_des, "alpha_mpc": alpha_des,
                "eta_ddot_mpc": eta_dd_des}


def state_mats(model, data):
    M = np.zeros((model.nv, model.nv))
    import mujoco
    mujoco.mj_fullM(model, M, data.qM)
    M6 = M[0:6, 0:6].copy()
    b6 = np.array(data.qfrc_bias[0:6]).copy()
    m13 = M[0:6, 6].copy()
    return M6, b6, m13


