"""P9.4: expanded Task-R search with joint torque, rotor trim and base target.

The controller is unchanged. The 12 parameters are six open-loop joint torque
Fourier coefficients, four constant rotor trims and two base-target offsets
(y,z). The base target offsets excite a body attitude reference through the
existing position loop; they are not a new attitude controller.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution

import p7_core as pc
import p9_check as ck

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"
BASE = dict(duration=3.0, arm_mass_kg=0.55, joint_freq_hz=2.0, phase=4.19,
            ref_mode="original")
TASK_ERROR_MAX = 0.12
ATT_MAX = 15.0
QVEL_MAX = 8.0


def _eval(params: np.ndarray, *, log: bool = False) -> tuple[float, dict]:
    p = np.asarray(params, float)
    b2, b3, a2, a3, p2, p3 = p[:6]

    def fn(t: float) -> list[float]:
        return [0.0,
                b2 + a2 * np.sin(2.0 * np.pi * 2.0 * t + p2),
                b3 + a3 * np.sin(2.0 * np.pi * 2.0 * t + p3)]

    trim = p[6:10] if len(p) >= 12 else np.zeros(4)
    off = np.array([0.0, p[10], p[11]]) if len(p) >= 12 else None
    s = pc.simulate("C", "fast_arm", tau_bias_fn=fn, rotor_trim=trim,
                    base_target_offset=off, collect_log=True, **BASE)
    cost = (float(s["task_error"])
            + 0.02 * max(0.0, float(s["max_base_attitude_deg"]) - ATT_MAX)
            + 0.005 * max(0.0, float(s["max_base_pos_error_m"]) - 0.5)
            + 0.005 * float(s["max_joint_velocity_excess_rad_s"]))
    return float(cost), s


def run_de(dim: int, seed: int, maxiter: int, popsize: int) -> dict:
    bounds = [(-5, 5), (-5, 5), (-5, 5), (-5, 5), (0, 2 * np.pi), (0, 2 * np.pi)]
    if dim == 12:
        bounds += [(-1.0, 1.0)] * 4 + [(-0.04, 0.04), (-0.04, 0.04)]
    t0 = time.perf_counter()
    res = differential_evolution(
        lambda p: _eval(p)[0], bounds, seed=seed, maxiter=maxiter,
        popsize=popsize, init="latinhypercube", polish=False, workers=1,
        updating="immediate", disp=False)
    elapsed = time.perf_counter() - t0
    cost, s = _eval(res.x)
    return {
        "dim": dim, "seed": seed, "n_evals": int(res.nfev),
        "elapsed_s": elapsed, "best_cost": float(cost),
        "best_params": res.x.tolist(),
        "best_metrics": {
            "task_success": bool(s["task_success"]),
            "task_error": float(s["task_error"]),
            "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
            "max_base_attitude_deg": float(s["max_base_attitude_trace"] if "max_base_attitude_trace" in s else s["max_base_attitude_deg"]),
            "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
            "max_joint_velocity_excess_rad_s": float(s["max_joint_velocity_excess_rad_s"]),
            "max_alloc_residual_pinv": float(s["max_alloc_residual"]),
            "safety_ok": bool(s["safety_ok"]),
            "flight_stable": bool(s["flight_stable"]),
            "first_events_s": s["first_events_s"],
        },
    }


def replay_best(r: dict) -> dict:
    p = np.array(r["best_params"], float)
    b2, b3, a2, a3, p2, p3 = p[:6]

    def fn(t: float) -> list[float]:
        return [0.0,
                b2 + a2 * np.sin(2.0 * np.pi * 2.0 * t + p2),
                b3 + a3 * np.sin(2.0 * np.pi * 2.0 * t + p3)]

    trim = p[6:10] if len(p) >= 12 else np.zeros(4)
    off = np.array([0.0, p[10], p[11]]) if len(p) >= 12 else None
    s = pc.simulate("C", "fast_arm", tau_bias_fn=fn, rotor_trim=trim,
                    base_target_offset=off, collect_log=True, **BASE)
    return {
        "task_success": bool(s["task_success"]),
        "task_error": float(s["task_error"]),
        "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
        "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
        "max_joint_velocity_excess_rad_s": float(s["max_joint_velocity_excess_rad_s"]),
        "max_alloc_residual_pinv": float(s["max_alloc_residual"]),
        "checker": ck.check_log(s["_log"], contact_task=False, stride=1),
        "first_events_s": s["first_events_s"],
    }


def main() -> None:
    t0 = time.perf_counter()
    expanded_11 = run_de(12, 11, maxiter=1, popsize=3)
    expanded_23 = run_de(12, 23, maxiter=1, popsize=3)
    baseline_6 = run_de(6, 31, maxiter=1, popsize=6)
    hot = {
        "source": "P8.2 C2 full feedforward/no trim",
        "params": [0.0] * 12,
        "replay": replay_best({"best_params": [0.0] * 12}),
    }
    for r in (expanded_11, expanded_23, baseline_6):
        r["replay"] = replay_best(r)
        r["checker"] = r["replay"]["checker"]
        r["classification"] = "WITNESS_FOUND" if r["replay"]["task_success"] else "NO_WITNESS_FOUND"
    payload = {
        "stage": "P9.4",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "task": "Task R: C2, 0.55 kg, 2.0 Hz, 3.0 s, 6 cycles, phase 4.19, original reference",
        "parameterisation": {
            "joint_torque": "b2,b3,a2,a3 (Nm) + p2,p3 (rad), 6 dims",
            "rotor_trim": "4 constant trims (N)",
            "body": "2 base-target offsets y,z (m) through existing position loop; no new attitude controller",
            "total_dims": 12,
        },
        "budget": {"expanded": "2 seeds x 108 evals", "baseline_6param": "1 seed x 108 evals",
                   "hot_start": "1 labelled replay"},
        "expanded_seed_11": expanded_11,
        "expanded_seed_23": expanded_23,
        "baseline_6param_seed_31": baseline_6,
        "hot_start": hot,
        "elapsed_s": time.perf_counter() - t0,
        "interpretation": "No finite-search failure is an infeasibility proof. A witness must pass Task R and the full checker.",
    }
    (OUT / "P9_4_EXPANDED_SEARCH.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    for name, r in (("expanded11", expanded_11), ("expanded23", expanded_23), ("baseline6", baseline_6)):
        print(name, r["n_evals"], round(r["elapsed_s"], 1), r["replay"]["task_success"],
              round(r["replay"]["task_error"], 3), round(r["replay"]["max_base_attitude_deg"], 1),
              r["replay"]["checker"]["margins"])


if __name__ == "__main__":
    main()
