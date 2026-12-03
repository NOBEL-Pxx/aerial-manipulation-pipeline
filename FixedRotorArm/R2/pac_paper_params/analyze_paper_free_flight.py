#!/usr/bin/env python3
"""Evaluate the PAC paper-parameter free-flight 4 N pulse run.

All metrics are recomputed from the actual pkl log, not from console output.
"""

from __future__ import annotations

import csv
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

RUN = sys.argv[1] if len(sys.argv) > 1 else "runs/free_flight_20261128_175233"
REF_X = 0.695
REF_POS = np.array([REF_X, 0.0, 1.0])
PULSE_T0, PULSE_T1 = 5.0, 20.0
STEADY = (10.0, 19.9)
FORCE_LIMITS = (0.25344, 11.979)
DF_LIMITS = (-20.0, 20.0)


def load_pkl(path):
    import pickle
    with open(path, "rb") as f:
        return pickle.load(f)


def main():
    pkl = [f for f in os.listdir(os.path.join(RUN, "logs")) if f.endswith(".pkl")][0]
    d = load_pkl(os.path.join(RUN, "logs", pkl))
    meta = json.load(open(os.path.join(RUN, "run_metadata.json"), encoding="utf-8"))

    t = np.asarray(d["times"])
    pos = np.asarray(d["actual_states"]["position"])
    quat = np.asarray(d["actual_states"]["quaternion"])
    vel = np.asarray(d["actual_states"]["velocity"])
    omega = np.asarray(d["actual_states"]["angular_velocity"])
    forces = np.asarray(d["actual_states"]["rotor_forces"])
    contact = np.asarray(d["actual_states"]["contact_forces"])
    controls = np.asarray(d["actual_controls"])
    solve = np.asarray(d["solve_times"])
    refq = np.array([np.cos(np.deg2rad(15.0)), 0.0, 0.0, np.sin(np.deg2rad(15.0))])

    disp = pos[:, 0] - REF_POS[0]
    pulse = (t >= PULSE_T0) & (t < PULSE_T1)
    pre = t < PULSE_T0
    post = t >= PULSE_T1 + 0.2

    steady_mask = (t >= STEADY[0]) & (t <= STEADY[1])
    steady_disp = float(np.mean(disp[steady_mask]))
    ideal_disp = -4.0 / 11.2

    peak_idx = int(np.argmin(disp))
    peak_disp = float(disp[peak_idx])
    peak_time = float(t[peak_idx])

    # settling to 2 % of the ideal steady displacement, first time and stays
    tol = 0.02 * abs(ideal_disp)
    settle_idx = None
    pulse_end_idx = int(np.searchsorted(t, STEADY[1]))
    for i in range(np.searchsorted(t, PULSE_T0), pulse_end_idx):
        if np.all(np.abs(disp[i:pulse_end_idx] - ideal_disp) <= tol):
            settle_idx = i
            break
    settle_time = None if settle_idx is None else float(t[settle_idx] - PULSE_T0)

    # release recovery to 1 cm
    rec_idx = None
    for i in range(np.searchsorted(t, PULSE_T1 + 0.2), len(t)):
        if np.all(np.abs(disp[i:]) <= 0.01):
            rec_idx = i
            break
    recovery_time = None if rec_idx is None else float(t[rec_idx] - PULSE_T1)

    # attitude error, quaternion geodesic
    rot_actual = Rotation.from_quat(quat[:, [1, 2, 3, 0]])
    rot_ref = Rotation.from_quat(refq[[1, 2, 3, 0]])
    att_err = np.degrees((rot_actual.inv() * rot_ref).magnitude())
    # magnitude() returns angle of the relative rotation already; inv*ref order
    att_err_pulse_max = float(np.max(att_err[pulse]))
    att_err_pulse_mean = float(np.mean(att_err[pulse]))
    att_err_all_max = float(np.max(att_err))

    f_min, f_max = float(np.min(forces)), float(np.max(forces))
    f_viol = int(np.sum((forces < FORCE_LIMITS[0] - 1e-9) | (forces > FORCE_LIMITS[1] + 1e-9)))
    u_min, u_max = float(np.min(controls)), float(np.max(controls))
    u_viol = int(np.sum((controls < DF_LIMITS[0] - 1e-9) | (controls > DF_LIMITS[1] + 1e-9)))

    est = contact[:, 0]
    truth = np.where(pulse, -4.0, 0.0)
    est_rmse = float(np.sqrt(np.mean((est - truth) ** 2)))
    est_pulse_mean = float(np.mean(est[pulse]))

    s = solve[solve > 0]
    solve_mean, solve_p95, solve_max = (
        float(np.mean(s) * 1000),
        float(np.percentile(s, 95) * 1000),
        float(np.max(s) * 1000),
    )

    metrics = {
        "run": RUN,
        "pkl": pkl,
        "samples": int(len(t)),
        "duration_s": float(t[-1]),
        "control_calls": int(len(s)),
        "reference_position": REF_POS.tolist(),
        "reference_quaternion_wxyz": refq.tolist(),
        "external_force_truth_N": [-4.0, 0.0, 0.0],
        "external_force_window_s": [PULSE_T0, PULSE_T1],
        "pre_pulse_mean_disp_x_m": float(np.mean(disp[pre])),
        "pre_pulse_std_disp_x_m": float(np.std(disp[pre])),
        "pulse_mean_disp_x_m": float(np.mean(disp[pulse])),
        "steady_window_s": list(STEADY),
        "steady_mean_disp_x_m": steady_disp,
        "steady_std_disp_x_m": float(np.std(disp[steady_mask])),
        "ideal_steady_disp_x_m": ideal_disp,
        "steady_error_vs_ideal_m": steady_disp - ideal_disp,
        "peak_disp_x_m": peak_disp,
        "peak_time_s": peak_time,
        "peak_overshoot_vs_steady_m": peak_disp - steady_disp,
        "settling_time_2pct_s": settle_time,
        "release_recovery_time_1cm_s": recovery_time,
        "post_release_mean_disp_x_m": float(np.mean(disp[post])),
        "post_release_max_abs_disp_x_m": float(np.max(np.abs(disp[post]))),
        "pos_error_rms_all_m": float(np.sqrt(np.mean(np.sum((pos - REF_POS) ** 2, axis=1)))),
        "pos_error_rms_pulse_m": float(np.sqrt(np.mean(np.sum((pos[pulse] - REF_POS) ** 2, axis=1)))),
        "att_error_max_all_deg": att_err_all_max,
        "att_error_max_pulse_deg": att_err_pulse_max,
        "att_error_mean_pulse_deg": att_err_pulse_mean,
        "rotor_force_min_N": f_min,
        "rotor_force_max_N": f_max,
        "rotor_limit_violations": f_viol,
        "control_min_N_per_s": u_min,
        "control_max_N_per_s": u_max,
        "control_limit_violations": u_viol,
        "contact_estimate_mean_pulse_N": est_pulse_mean,
        "contact_estimate_rmse_vs_truth_N": est_rmse,
        "solve_time_mean_ms": solve_mean,
        "solve_time_p95_ms": solve_p95,
        "solve_time_max_ms": solve_max,
        "solver_status_counts": meta.get("solver_status_counts", {}),
        "control_weight_used": meta.get("control_weight_used"),
        "classification": meta.get("classification"),
    }

    out_json = os.path.join(RUN, "metrics.json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(metrics, f, indent=2, ensure_ascii=False)

    rows = [
        ("steady_displacement_x_m", steady_disp, "m", ideal_disp, "paper ideal -4/11.2 (Section IV-B, Fig. 4 steady state)", "IDEAL_VALUE_ONLY"),
        ("steady_error_vs_ideal_m", steady_disp - ideal_disp, "m", 0.0, "ideal zero", "IDEAL_VALUE_ONLY"),
        ("peak_displacement_x_m", peak_disp, "m", "", "Fig. 4 curve read-off not digitised", "NOT_NUMERICALLY_COMPARABLE"),
        ("peak_time_s", peak_time, "s", "", "Fig. 4 curve read-off not digitised", "NOT_NUMERICALLY_COMPARABLE"),
        ("settling_time_2pct_s", settle_time if settle_time is not None else "", "s", "", "Fig. 4 curve read-off not digitised", "NOT_NUMERICALLY_COMPARABLE"),
        ("release_recovery_time_1cm_s", recovery_time if recovery_time is not None else "", "s", "", "Fig. 4 curve read-off not digitised", "NOT_NUMERICALLY_COMPARABLE"),
        ("pre_pulse_std_x_m", metrics["pre_pulse_std_disp_x_m"], "m", 0.0, "hover", "IDEAL_VALUE_ONLY"),
        ("att_error_max_pulse_deg", att_err_pulse_max, "deg", "", "Fig. 4 does not report numeric attitude error", "NOT_NUMERICALLY_COMPARABLE"),
        ("rotor_force_max_N", f_max, "N", "", "paper actuator limits UNSPECIFIED", "LIMIT_CHECK_ONLY"),
        ("rotor_limit_violations", f_viol, "count", 0, "author repo force limits [0.25344, 11.979] N", "IMPLEMENTATION_LIMIT"),
        ("control_max_N_per_s", u_max, "N/s", 20.0, "Fig. 6 dashed +/-20 N/s; paper exact values UNSPECIFIED", "FIGURE_DERIVED_LIMIT"),
        ("control_limit_violations", u_viol, "count", 0, "implementation [-20, +20] N/s", "IMPLEMENTATION_LIMIT"),
        ("contact_estimate_mean_pulse_N", est_pulse_mean, "N", -4.0, "known simulated pulse", "HARNESS_TRUTH"),
        ("contact_estimate_rmse_vs_truth_N", est_rmse, "N", 0.0, "known simulated pulse", "HARNESS_TRUTH"),
        ("solve_time_mean_ms", solve_mean, "ms", 2.19, "paper average computation 2.19 ms (MATMPC, different solver)", "NOT_SOLVER_COMPARABLE"),
        ("solve_time_p95_ms", solve_p95, "ms", "", "paper does not report p95", "NOT_NUMERICALLY_COMPARABLE"),
        ("solver_all_status_0", int(meta.get("solver_status_counts", {}).get("0", 0) == len(s)), "bool", 1, "all calls status 0", "IMPLEMENTATION"),
    ]
    csv_path = os.path.join(RUN, "free_flight_comparison.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["metric", "pac_paper_params_value", "unit", "paper_reference_value", "paper_source", "comparability"])
        for r in rows:
            w.writerow(r)

    print(json.dumps(metrics, indent=2, ensure_ascii=False))
    print("wrote", out_json, csv_path)


if __name__ == "__main__":
    main()
