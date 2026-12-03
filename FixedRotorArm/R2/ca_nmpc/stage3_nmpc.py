#!/usr/bin/env python3
"""Stage 3 CA-NMPC (15-state, 5-input, N=20, dt=0.05, 100 Hz) and INDI."""

import math
import time
from dataclasses import dataclass

import casadi as ca
import mujoco
import numpy as np

import stage3_common as c

# ---- frozen Stage 3 assumptions -------------------------------------------------
M_TOTAL = 0.828
G = 9.81
I_B = np.diag([0.00320, 0.00320, 0.00540])
ARM_KP = 4.0
ARM_KD = 0.2
ARM_TAU_MAX = 0.5
N = 20
DT = 0.05
NX = 15
NU = 5
F_MIN, F_MAX = 0.0, 4.0
ETA_MIN, ETA_MAX = math.radians(-120.0), math.radians(120.0)

# H_body maps [f1..f4] to [Fz, tx, ty, tz].  kappa=0.02, arm=0.35.
H_BODY4 = np.array([
    [1.0, 1.0, 1.0, 1.0],
    [0.35, 0.35, -0.35, -0.35],
    [-0.35, 0.35, 0.35, -0.35],
    [0.02, -0.02, 0.02, -0.02],
])


def quat_mul_sym(a, b):
    return ca.vertcat(
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    )


def qerr_sym(q, qref):
    qc = ca.vertcat(q[0], -q[1], -q[2], -q[3])
    e = quat_mul_sym(qc, qref)
    return e[1:4]


def rot_sym(q):
    w, x, y, z = q[0], q[1], q[2], q[3]
    return ca.vertcat(
        ca.horzcat(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        ca.horzcat(2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        ca.horzcat(2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def r_ee_sym(eta):
    return ca.vertcat(0.05 + 0.205 * ca.cos(eta), 0.0, -0.205 * ca.sin(eta))


def ee_axis_sym(eta):
    return ca.vertcat(ca.cos(eta), 0.0, -ca.sin(eta))


def f_dyn(x, u):
    p = x[0:3]
    v = x[3:6]
    q = x[6:10]
    omega = x[10:13]
    eta = x[13]
    eta_dot = x[14]
    f = u[0:4]
    eta_cmd = u[4]
    R = rot_sym(q)
    fz = ca.sum1(f)
    thrust_w = R @ ca.vertcat(0.0, 0.0, fz)
    a = (thrust_w + ca.vertcat(0.0, 0.0, -M_TOTAL * G)) / M_TOTAL
    tau_b = H_BODY4[1:4, :] @ f
    tau = tau_b - ca.cross(omega, I_B @ omega)
    alpha = ca.solve(I_B, tau)
    B = ca.vertcat(
        ca.horzcat(-q[1], -q[2], -q[3]),
        ca.horzcat(q[0], -q[3], q[2]),
        ca.horzcat(q[3], q[0], -q[1]),
        ca.horzcat(-q[2], q[1], q[0]),
    )
    qdot = 0.5 * (B @ omega)
    eta_ddot = ARM_KP * (eta_cmd - eta) - ARM_KD * eta_dot
    return ca.vertcat(p + DT * v, v + DT * a, q + DT * qdot,
                      omega + DT * alpha, eta + DT * eta_dot, eta_dot + DT * eta_ddot)


def rk4(x, u):
    k1 = f_dyn(x, u)
    # f_dyn already integrates over DT; for a genuine RK4 we need derivative form.
    # Use a derivative-only variant below instead of this helper.
    raise NotImplementedError


def f_deriv(x, u):
    p = x[0:3]
    v = x[3:6]
    q = x[6:10]
    omega = x[10:13]
    eta = x[13]
    eta_dot = x[14]
    f = u[0:4]
    eta_cmd = u[4]
    R = rot_sym(q)
    fz = ca.sum1(f)
    thrust_w = R @ ca.vertcat(0.0, 0.0, fz)
    a = (thrust_w + ca.vertcat(0.0, 0.0, -M_TOTAL * G)) / M_TOTAL
    tau_b = H_BODY4[1:4, :] @ f
    tau = tau_b - ca.cross(omega, I_B @ omega)
    alpha = ca.solve(I_B, tau)
    B = ca.vertcat(
        ca.horzcat(-q[1], -q[2], -q[3]),
        ca.horzcat(q[0], -q[3], q[2]),
        ca.horzcat(q[3], q[0], -q[1]),
        ca.horzcat(-q[2], q[1], q[0]),
    )
    qdot = 0.5 * (B @ omega)
    eta_ddot = ARM_KP * (eta_cmd - eta) - ARM_KD * eta_dot
    return ca.vertcat(v, a, qdot, alpha, eta_dot, eta_ddot)


def rk4_step(x, u):
    k1 = f_deriv(x, u)
    k2 = f_deriv(x + DT / 2 * k1, u)
    k3 = f_deriv(x + DT / 2 * k2, u)
    k4 = f_deriv(x + DT * k3, u)
    return x + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


class NMPC:
    def __init__(self, use_ee=True):
        self.use_ee = use_ee
        self.opti = ca.Opti()
        self.X = self.opti.variable(NX, N + 1)
        self.U = self.opti.variable(NU, N)
        self.x0p = self.opti.parameter(NX)
        self.pref = self.opti.parameter(3)
        self.etaref = self.opti.parameter(1)
        self.qref = np.array([1.0, 0.0, 0.0, 0.0])

        self.opti.subject_to(self.X[:, 0] == self.x0p)
        for k in range(N):
            self.opti.subject_to(self.X[:, k + 1] == rk4_step(self.X[:, k], self.U[:, k]))
            self.opti.subject_to(self.opti.bounded(F_MIN, self.U[0:4, k], F_MAX))
            self.opti.subject_to(self.opti.bounded(ETA_MIN, self.U[4, k], ETA_MAX))

        Qp = np.diag([0.2, 0.2, 0.5])
        QpE = 200.0 * np.eye(3)
        QnE = 200.0 * np.eye(3)
        Qq = np.diag([0.5, 0.5, 100.0])
        Qv = np.eye(3)
        Qw = np.eye(3)
        Qe = np.array([[10.0]])
        Qed = np.array([[1.0]])
        Qu = np.diag([0.6, 0.6, 0.6, 0.6, 0.1])
        cost = 0
        for k in range(N + 1):
            e_p = self.X[0:3, k] - self.pref
            e_ee = (self.X[0:3, k] + rot_sym(self.X[6:10, k]) @ r_ee_sym(self.X[13, k])
                    - (self.pref + r_ee_sym(self.etaref)))
            e_n = ee_axis_sym(self.X[13, k]) - ee_axis_sym(self.etaref)
            e_q = qerr_sym(self.X[6:10, k], self.qref)
            e_v = self.X[3:6, k]
            e_w = self.X[10:13, k]
            e_eta = self.X[13, k] - self.etaref
            e_etad = self.X[14, k]
            w = 1.0 if k < N else 10.0
            stage = (ca.dot(e_p, Qp @ e_p) + ca.dot(e_q, Qq @ e_q)
                     + ca.dot(e_v, Qv @ e_v) + ca.dot(e_w, Qw @ e_w)
                     + Qe[0, 0] * e_eta ** 2 + Qed[0, 0] * e_etad ** 2)
            if self.use_ee:
                stage += ca.dot(e_ee, QpE @ e_ee) + ca.dot(e_n, QnE @ e_n)
            cost += w * stage
        for k in range(N):
            e_u = self.U[:, k]
            cost += ca.dot(e_u, Qu @ e_u)
        self.opti.minimize(cost)
        opts = {
            "ipopt": {
                "max_iter": 60,
                "print_level": 0,
                "tol": 1e-4,
                "acceptable_tol": 1e-3,
                "warm_start_init_point": "yes",
            },
            "print_time": False,
        }
        self.opti.solver("ipopt", opts)

    def solve(self, x0, p_ref, eta_ref, prev=None):
        self.opti.set_value(self.x0p, x0)
        self.opti.set_value(self.pref, p_ref)
        self.opti.set_value(self.etaref, eta_ref)
        if prev is None:
            X0 = np.tile(x0.reshape(-1, 1), (1, N + 1))
            U0 = np.tile(np.array([c.MASS_TOTAL * G / 4.0] * 4 + [eta_ref]), (N, 1)).T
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
        solve_time = time.perf_counter() - t0
        return {
            "ok": ok,
            "status": status,
            "X": Xs,
            "U": Us,
            "cost": cost,
            "iters": iters,
            "solve_time": solve_time,
        }


@dataclass
class Filter1:
    fc: float
    zeta: float = 1.0

    def __post_init__(self):
        self.w = 2 * math.pi * self.fc
        self.x1 = 0.0
        self.x2 = 0.0
        self.init = False

    def reset(self, value):
        self.x1 = float(value)
        self.x2 = 0.0
        self.init = True

    def update(self, u, dt):
        if not self.init:
            self.reset(u)
            return self.x1
        a = self.w * self.w * (float(u) - self.x1) - 2 * self.zeta * self.w * self.x2
        self.x2 += dt * a
        self.x1 += dt * self.x2
        return self.x1


@dataclass
class Filter2:
    fc: float
    zeta: float = 1.0

    def __post_init__(self):
        self.w = 2 * math.pi * self.fc
        self.x1 = np.zeros(3)
        self.x2 = np.zeros(3)
        self.init = False

    def reset(self, value):
        self.x1 = np.array(value, dtype=float)
        self.x2 = np.zeros(3)
        self.init = True

    def update(self, u, dt):
        if not self.init:
            self.reset(u)
            return self.x1.copy()
        # stable semi-implicit integration of 2nd order low-pass
        a = self.w * self.w * (np.asarray(u) - self.x1) - 2 * self.zeta * self.w * self.x2
        self.x2 = self.x2 + dt * a
        self.x1 = self.x1 + dt * self.x2
        return self.x1.copy()


def qpos_to_state(data):
    return np.concatenate([
        np.array(data.qpos[0:3]),
        np.array(data.qvel[0:3]),
        np.array(data.qpos[3:7]),
        np.array(data.qvel[3:6]),
        np.array(data.qpos[7:8]),
        np.array(data.qvel[6:7]),
    ]).astype(float)


def state_to_qpos(state):
    return np.array([*state[0:3], *state[6:10], state[13]])


def body_rot(data):
    return np.array(data.qpos[3:7])  # quaternion is enough for this helper
