"""P12.1: quasi-static necessary conditions and a full-MuJoCo virtual-contact
static-equilibrium search for 5/8/10/12 N.

The numerical model disables the penalty contact geoms and applies the wall
reaction as an explicit point wrench at the l2 capsule's wall-side tip.  The
full multibody mass matrix, gravity, rotor geometry, joint coordinates and
joint torques are retained.  A zero generalized-force residual therefore
certifies a static force/moment balance; it is not an actual compliant-contact
penetration solution.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import mujoco
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import fra_lib as fl

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
REPORTS.mkdir(parents=True, exist_ok=True)

G = 9.81
M_TOTAL = 2.15
BASE_TARGET = np.array([0.0, 0.0055, 1.60])
SITE_TARGET = np.array([0.0, 0.4255, 1.52])
CONTACT_POINT = np.array([0.0, 0.450, 1.52])
BASE_TOL = 0.05
ATT_LIMIT_DEG = 15.0
THRUST_MAX = 20.0
TAU_MAX = 5.0
MU = 0.50  # actual nominal wall sliding friction in fra_lib.load_model_contact
FN_LIST = (5.0, 8.0, 10.0, 12.0)


def quat_from_rotvec(rv: np.ndarray) -> np.ndarray:
    q = Rotation.from_rotvec(np.asarray(rv, float)).as_quat()  # x,y,z,w
    return np.array([q[3], q[0], q[1], q[2]], float)


def make_model() -> mujoco.MjModel:
    m = fl.load_model_contact("nominal")
    # No penalty contacts: the wall reaction is an explicit virtual wrench.
    m.geom_contype[:] = 0
    m.geom_conaffinity[:] = 0
    return m


MODEL = make_model()


def residual(x: np.ndarray, fn: float) -> np.ndarray:
    p = x[0:3]
    rv = x[3:6]
    q = x[6:9]
    thrust = x[9:13]
    tau = x[13:16]
    ft = float(x[16])

    d = mujoco.MjData(MODEL)
    d.qpos[:3] = p
    d.qpos[3:7] = quat_from_rotvec(rv)
    d.qpos[7:10] = q
    d.qvel[:] = 0.0
    d.qacc[:] = 0.0
    d.qfrc_applied[:] = 0.0
    mujoco.mj_forward(MODEL, d)

    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, d.qpos[3:7])
    R = R.reshape(3, 3)
    qfrc = np.zeros(MODEL.nv)
    for i in range(4):
        force_w = R @ np.array([0.0, 0.0, thrust[i]])
        torque_w = R @ np.array([0.0, 0.0, fl.DRAG_K * fl.ROTOR_SPIN[i] * thrust[i]])
        point = p + R @ fl.ROTOR_POS[i]
        mujoco.mj_applyFT(MODEL, d, force_w, torque_w, point, MODEL.body("base").id, qfrc)
    qfrc[6:9] += tau
    # Wall normal is -y; positive ft is upward.  The l2 capsule touches the
    # wall at a point 0.025 m ahead of the ee_site.
    mujoco.mj_applyFT(MODEL, d, np.array([0.0, -fn, ft]), np.zeros(3),
                      CONTACT_POINT, MODEL.body("l2").id, qfrc)

    eq = qfrc - np.asarray(d.qfrc_bias, float)
    fk = fl.arm_fk(p, R, q)
    geom = fk["ee"] - SITE_TARGET
    att = float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
    att_pen = max(0.0, att - ATT_LIMIT_DEG)
    base_pen = max(0.0, float(np.linalg.norm(p - BASE_TARGET)) - BASE_TOL)
    # Normal-force residual is not included: fn is an input equality.
    return np.concatenate([eq, 10.0 * geom, [10.0 * att_pen, 10.0 * base_pen]])


def bounds_for(fn: float) -> tuple[np.ndarray, np.ndarray]:
    lb = np.concatenate([
        BASE_TARGET - BASE_TOL,
        [-np.deg2rad(ATT_LIMIT_DEG)] * 3,
        [-np.pi] * 3,
        [0.0] * 4,
        [-TAU_MAX] * 3,
        [-MU * fn],
    ])
    ub = np.concatenate([
        BASE_TARGET + BASE_TOL,
        [np.deg2rad(ATT_LIMIT_DEG)] * 3,
        [np.pi] * 3,
        [THRUST_MAX] * 4,
        [TAU_MAX] * 3,
        [MU * fn],
    ])
    return lb, ub


def starts(fn: float) -> list[np.ndarray]:
    out = []
    for py, pz, pitch_deg, q0 in (
        (0.045, 1.600, 15.0, 0.0),
        (0.052, 1.550, 13.0, 0.0),
        (0.030, 1.580, 10.0, 0.0),
        (0.050, 1.570, 15.0, 0.10),
    ):
        p = np.array([0.0, py, pz])
        R = Rotation.from_rotvec([-math.radians(pitch_deg), 0.0, 0.0]).as_matrix()
        q = fl.q_from_ee_target(p, R, SITE_TARGET, q0=q0)
        total_t = fn / max(1e-9, math.sin(math.radians(pitch_deg)))
        x = np.concatenate([
            p, [-math.radians(pitch_deg), 0.0, 0.0], q,
            np.full(4, min(THRUST_MAX, total_t / 4.0)), np.zeros(3), [0.0],
        ])
        out.append(x)
    return out


def solve_one(fn: float) -> dict[str, Any]:
    lb, ub = bounds_for(fn)
    best = None
    for x0 in starts(fn):
        x0 = np.minimum(np.maximum(x0, lb + 1e-9), ub - 1e-9)
        try:
            res = least_squares(residual, x0, args=(fn,), bounds=(lb, ub),
                                max_nfev=1200, xtol=1e-11, ftol=1e-11, gtol=1e-11)
        except Exception as exc:  # noqa: BLE001
            print("solve exception", fn, exc)
            continue
        rec = {
            "fn_target_N": float(fn), "cost": float(res.cost),
            "max_abs_generalized_residual_N_or_Nm": float(np.max(np.abs(res.fun[:9]))),
            "max_abs_geometry_residual_m": float(np.max(np.abs(res.fun[9:12]) / 10.0)),
            "attitude_penalty_deg": float(res.fun[12] / 10.0),
            "base_penalty_m": float(res.fun[13] / 10.0),
            "success": bool(res.success), "status": int(res.status),
            "nfev": int(res.nfev), "x": [float(v) for v in res.x],
            "fun": [float(v) for v in res.fun],
        }
        if best is None or rec["cost"] < best["cost"]:
            best = rec
    if best is None:
        raise RuntimeError(f"no static solve result for Fn={fn}")
    # Decode the best point and verify the generalized acceleration.
    x = np.asarray(best["x"], float)
    p = x[:3]
    rv = x[3:6]
    q = x[6:9]
    thrust = x[9:13]
    tau = x[13:16]
    ft = float(x[16])
    d = mujoco.MjData(MODEL)
    d.qpos[:3] = p
    d.qpos[3:7] = quat_from_rotvec(rv)
    d.qpos[7:10] = q
    d.qvel[:] = 0
    d.qacc[:] = 0
    d.qfrc_applied[:] = 0
    mujoco.mj_forward(MODEL, d)
    R = fl.R_of(d)
    qfrc = np.zeros(MODEL.nv)
    for i in range(4):
        fw = R @ np.array([0.0, 0.0, thrust[i]])
        tw = R @ np.array([0.0, 0.0, fl.DRAG_K * fl.ROTOR_SPIN[i] * thrust[i]])
        mujoco.mj_applyFT(MODEL, d, fw, tw, p + R @ fl.ROTOR_POS[i],
                          MODEL.body("base").id, qfrc)
    qfrc[6:9] += tau
    mujoco.mj_applyFT(MODEL, d, np.array([0.0, -fn, ft]), np.zeros(3),
                      CONTACT_POINT, MODEL.body("l2").id, qfrc)
    d.qfrc_applied[:] = qfrc
    mujoco.mj_forward(MODEL, d)
    qacc = np.asarray(d.qacc, float)
    fk = fl.arm_fk(p, R, q)
    att = math.degrees(math.acos(float(np.clip((np.trace(R) - 1) / 2, -1, 1))))
    best.update({
        "base_p_m": [float(v) for v in p],
        "base_att_deg": float(att),
        "thrust_tilt_deg": float(math.degrees(math.acos(float(np.clip(R[2, 2], -1, 1))))),
        "joint_q_rad": [float(v) for v in q],
        "ee_m": [float(v) for v in fk["ee"]],
        "thrusts_N": [float(v) for v in thrust],
        "joint_tau_Nm": [float(v) for v in tau],
        "friction_tangent_N": float(ft),
        "friction_ratio_abs": float(abs(ft) / fn),
        "max_abs_qacc": float(np.max(np.abs(qacc))),
        "base_pos_error_m": float(np.linalg.norm(p - BASE_TARGET)),
        "max_thrust_N": float(np.max(thrust)),
        "max_abs_tau_Nm": float(np.max(np.abs(tau))),
        "contact_point_m": [float(v) for v in CONTACT_POINT],
    })
    best["solver_ok"] = bool(
        best["max_abs_generalized_residual_N_or_Nm"] < 1e-5
        and best["max_abs_geometry_residual_m"] < 1e-5
        and best["attitude_penalty_deg"] < 1e-5
        and best["max_abs_qacc"] < 1e-5
        and best["base_penalty_m"] < 1e-5
    )
    return best


def main() -> None:
    mg = M_TOTAL * G
    pure_normal = mg * math.tan(math.radians(ATT_LIMIT_DEG))
    # Upper static normal force with friction: allocate the entire friction
    # budget to vertical support in the direction that permits the largest Fn.
    fric_bound = mg / (1.0 / math.tan(math.radians(ATT_LIMIT_DEG)) - MU)
    analytical = {
        "mass_kg": M_TOTAL, "g_m_s2": G, "mu_wall_sliding": MU,
        "attitude_limit_deg": ATT_LIMIT_DEG,
        "pure_normal_bound_N": pure_normal,
        "friction_assisted_bound_N": fric_bound,
        "assumptions": [
            "single vertical wall, no other external force",
            "static equilibrium (zero COM acceleration and zero angular acceleration)",
            "thrust axis tilt <= 15 deg; all four rotors bounded by 20 N each",
            "Coulomb wall friction with sliding coefficient 0.5; vertical friction only",
            "friction direction chosen to maximize admissible normal force; no x/lateral force",
        ],
    }
    records = []
    for fn in FN_LIST:
        rec = solve_one(fn)
        if fn > fric_bound + 1e-9:
            status = "ANALYTICAL_CONSTRAINT_VIOLATION"
        elif rec["solver_ok"]:
            status = "STATIC_EQUILIBRIUM_FOUND"
        else:
            status = "NUMERICAL_EQUILIBRIUM_NOT_FOUND"
        rec["status"] = status
        rec["analytical_bound_exceeded"] = bool(fn > fric_bound + 1e-9)
        rec["note"] = (
            "Numerical failure is not an infeasibility proof; the analytic bound "
            "is the proof under the stated assumptions." if not rec["solver_ok"] else
            "Zero generalized-force residual and zero qacc; virtual point contact."
        )
        records.append(rec)
        print(fn, status, "cost", rec["cost"], "res", rec["max_abs_generalized_residual_N_or_Nm"],
              "qacc", rec["max_abs_qacc"], "att", rec["base_att_deg"])

    payload = {
        "stage": "P12.1", "certified": False, "px4_native_baseline": False,
        "model_sha256": __import__("hashlib").sha256((ROOT / "models" / "fra_model.xml").read_bytes()).hexdigest(),
        "analytical": analytical, "records": records,
        "interpretation": {
            "5N": next(r["status"] for r in records if r["fn_target_N"] == 5.0),
            "8N": next(r["status"] for r in records if r["fn_target_N"] == 8.0),
            "10N": next(r["status"] for r in records if r["fn_target_N"] == 10.0),
            "12N": next(r["status"] for r in records if r["fn_target_N"] == 12.0),
            "strongest_statement": (
                "Under the stated single-wall/static/Coulomb assumptions, the 15 deg "
                "attitude limit admits a static normal force no larger than "
                f"{fric_bound:.6f} N; therefore 8, 10 and 12 N are analytically "
                "incompatible with static equilibrium. Numerical failure for those "
                "targets is corroborating, not the proof."
            ),
        },
    }
    (REPORTS / "P12_1_STATIC.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    with (REPORTS / "P12_1_STATIC.csv").open("w", encoding="utf-8") as f:
        f.write("fn_target_N,status,cost,max_abs_generalized_residual,max_abs_geometry_residual,"
                "attitude_deg,base_pos_error_m,max_thrust_N,max_abs_tau_Nm,friction_ratio,abs_qacc\n")
        for r in records:
            f.write(f"{r['fn_target_N']},{r['status']},{r['cost']},"
                    f"{r['max_abs_generalized_residual_N_or_Nm']},"
                    f"{r['max_abs_geometry_residual_m']},{r['base_att_deg']},"
                    f"{r['base_pos_error_m']},{r['max_thrust_N']},{r['max_abs_tau_Nm']},"
                    f"{r['friction_ratio_abs']},{r['max_abs_qacc']}\n")


if __name__ == "__main__":
    main()
