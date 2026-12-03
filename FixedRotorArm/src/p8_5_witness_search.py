"""P8.5: independent witness search for C2.

Problem 1: can any extra joint-torque program make the ORIGINAL reference succeed?
Problem 2: if joint timing is allowed to be re-parameterised, can the same task
(amplitude, base goal, tolerances, hard limits) succeed?

Both use the original MuJoCo forward dynamics. A candidate is only recorded as
a witness if the unchanged task criterion and hard limits pass on replay.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution, minimize

import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

BASE = dict(arm_mass_kg=0.55, joint_freq_hz=2.0, phase=4.19, duration=3.0)
TASK_ERROR_MAX = 0.12
ATT_MAX_DEG = 15.0


def metrics(s: dict) -> dict:
    return {
        "task_success": bool(s["task_success"]),
        "task_error": float(s["task_error"]),
        "safety_ok": bool(s["safety_ok"]),
        "flight_stable": bool(s["flight_stable"]),
        "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
        "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
        "first_events_s": s["first_events_s"],
    }


def eval_tau(params: np.ndarray, mode: str = "C") -> tuple[float, dict]:
    b2, b3, a2, a3, p2, p3 = [float(v) for v in params]
    def fn(t: float) -> list[float]:
        return [0.0,
                b2 + a2 * np.sin(2.0 * np.pi * 2.0 * t + p2),
                b3 + a3 * np.sin(2.0 * np.pi * 2.0 * t + p3)]
    s = pc.simulate(mode, "fast_arm", tau_bias_fn=fn, **BASE)
    cost = s["task_error"] + 0.02 * max(0.0, s["max_base_attitude_deg"] - ATT_MAX_DEG)
    cost += 0.005 * max(0.0, s["max_base_pos_error_m"] - 0.5)
    return float(cost), s


def search_problem1(seed: int, n_random: int = 30) -> dict:
    rng = np.random.default_rng(seed)
    bounds = [(-5, 5), (-5, 5), (-5, 5), (-5, 5), (0, 2 * np.pi), (0, 2 * np.pi)]
    t0 = time.perf_counter()
    records = []
    best = None
    for _ in range(n_random):
        p = np.array([rng.uniform(lo, hi) for lo, hi in bounds])
        c, s = eval_tau(p)
        records.append({"params": p.tolist(), "cost": c, "success": bool(s["task_success"]),
                        "att": float(s["max_base_attitude_deg"]),
                        "base": float(s["max_base_pos_error_m"])})
        if best is None or c < best[0]:
            best = (c, p, s)
    # Local polish from the best random point.
    res = minimize(lambda p: eval_tau(p)[0], best[1], method="Powell",
                   bounds=bounds, options={"maxfev": 25, "xtol": 0.05, "ftol": 0.02})
    c, s = eval_tau(res.x)
    records.append({"params": res.x.tolist(), "cost": float(c), "success": bool(s["task_success"]),
                    "att": float(s["max_base_attitude_deg"]), "base": float(s["max_base_pos_error_m"]),
                    "stage": "powell"})
    if c < best[0]:
        best = (c, res.x, s)
    elapsed = time.perf_counter() - t0
    return {
        "seed": seed,
        "n_evals": len(records),
        "elapsed_s": elapsed,
        "best_cost": float(best[0]),
        "best_params": best[1].tolist(),
        "best_metrics": metrics(best[2]),
        "all_records": records,
    }


def eval_time(params: np.ndarray, mode: str = "C") -> tuple[float, dict]:
    scale, shift = [float(v) for v in params]
    s = pc.simulate(mode, "fast_arm", duration=3.0, arm_mass_kg=0.55,
                    joint_freq_hz=2.0 * scale, phase=4.19 + shift, ref_mode="smooth")
    cost = s["task_error"] + 0.02 * max(0.0, s["max_base_attitude_deg"] - ATT_MAX_DEG)
    cost += 0.005 * max(0.0, s["max_base_pos_error_m"] - 0.5)
    return float(cost), s


def search_problem2(seed: int) -> dict:
    t0 = time.perf_counter()
    res = differential_evolution(
        lambda p: eval_time(p)[0], bounds=[(0.25, 1.0), (0.0, 2 * np.pi)],
        seed=seed, maxiter=6, popsize=5, tol=0.01, polish=True, workers=1)
    c, s = eval_time(res.x)
    elapsed = time.perf_counter() - t0
    return {
        "seed": seed,
        "n_evals": int(res.nfev),
        "elapsed_s": elapsed,
        "best_cost": float(c),
        "best_params": {"freq_scale": float(res.x[0]), "phase_shift": float(res.x[1]),
                        "freq_hz": float(2.0 * res.x[0]), "phase_rad": float(4.19 + res.x[1])},
        "best_metrics": metrics(s),
    }


def grid_problem2() -> dict:
    """Coarse deterministic search, independent of the DE initialisations."""
    rows = []
    for scale in (0.250, 0.300, 0.350, 0.375, 0.400, 0.450, 0.500, 0.600, 0.750, 1.000):
        for shift in (0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0):
            c, s = eval_time(np.asarray([scale, shift]))
            rows.append({
                "freq_scale": scale, "phase_shift": shift,
                "cost": c, "task_success": bool(s["task_success"]),
                "task_error": float(s["task_error"]),
                "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
                "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
            })
    best = min(rows, key=lambda r: r["cost"])
    return {"n_evals": len(rows), "best": best, "rows": rows}


def main() -> None:
    payload = {
        "description": "P8.5 C2 independent feasibility witness search",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "condition": BASE,
        "task_tolerance": {"task_error_max": TASK_ERROR_MAX, "attitude_max_deg": ATT_MAX_DEG,
                           "safety_30N": True, "tau_max_Nm": pc.TAU_MAX if hasattr(pc, "TAU_MAX") else 5.0},
        "problem1_original_reference": [],
        "problem2_time_reparameterised": [],
        "problem2_grid": {},
        "classification": {},
    }
    # Explicit warm start: the failed original controller, labelled by source.
    _, warm = eval_tau(np.zeros(6))
    payload["warm_start_from_failed_controller"] = {
        "source": "P7/P8.2 original C2 mode C, no extra joint torque",
        "metrics": metrics(warm),
    }
    for seed in (11, 23):
        out = search_problem1(seed)
        payload["problem1_original_reference"].append(out)
        print("P1 seed", seed, out["best_cost"], out["best_metrics"])
    grid = grid_problem2()
    payload["problem2_grid"] = grid
    print("P2 grid", grid["best"])

    for seed in (11, 23):
        out = search_problem2(seed)
        payload["problem2_time_reparameterised"].append(out)
        print("P2 seed", seed, out["n_evals"], out["best_cost"], out["best_metrics"])

    # Final replay of the best candidates with unchanged dynamics and task limits.
    best1 = min(payload["problem1_original_reference"], key=lambda r: r["best_cost"])
    c1, s1 = eval_tau(np.asarray(best1["best_params"]))
    best2 = min([{"cost": r["best_cost"], "params": r["best_params"]} for r in payload["problem2_time_reparameterised"]]
                + [{"cost": grid["best"]["cost"],
                    "params": {"freq_scale": grid["best"]["freq_scale"],
                               "phase_shift": grid["best"]["phase_shift"]}}],
                key=lambda r: r["cost"])
    c2, s2 = eval_time(np.asarray([best2["params"]["freq_scale"],
                                  best2["params"]["phase_shift"]]))
    payload["problem1_replay"] = {"metrics": metrics(s1), "replay_match": bool(s1["task_success"] == best1["best_metrics"]["task_success"])}
    payload["problem2_replay"] = {"metrics": metrics(s2), "replay_match": bool(abs(c2 - best2["cost"]) < 1e-9),
                                  "candidate": {"freq_scale": best2["params"]["freq_scale"],
                                                "phase_shift": best2["params"]["phase_shift"],
                                                "freq_hz": 2.0 * best2["params"]["freq_scale"],}}
    if s1["task_success"]:
        payload["classification"]["problem1"] = "REFERENCE_TRACKING_WITNESS"
    else:
        payload["classification"]["problem1"] = "NO_WITNESS_FOUND"
    if s2["task_success"]:
        payload["classification"]["problem2"] = "TASK_FEASIBLE_WITNESS"
    else:
        payload["classification"]["problem2"] = "NO_WITNESS_FOUND"
    payload["classification"]["note"] = (
        "problem2 changes only joint timing; task amplitude, base goal, tolerances and hard limits are unchanged. "
        "It is not a witness for the original 2.0 Hz reference.")
    (OUT / "P8_5_WITNESS_SEARCH.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                                                  encoding="utf-8")
    print("classification", payload["classification"])
    print("written")


if __name__ == "__main__":
    main()
