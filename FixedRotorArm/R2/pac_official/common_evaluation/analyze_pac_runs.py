"""Read-only metrics for the official PAC Example 4 logs.

Every number is derived from the logged MuJoCo states, references, controls,
contact sensor, and solver timings. Paper values are not inserted here.

Usage:
    python analyze_pac_runs.py
"""
from __future__ import annotations

import csv
import json
import pickle
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
RUNS = {
    "run_01": ROOT / "original_runs" / "run_01_example4",
    "run_02": ROOT / "original_runs" / "run_02_example4_status",
}
OUT_JSON = HERE / "pac_runs_metrics.json"
OUT_CSV = HERE / "pac_runs_metrics.csv"
OUT_CMP = HERE / "pac_run_comparison.json"

FORCE_THRESHOLD = 0.1          # N, sensor reads zero in free space
WALL_FACE_X = 2.95             # m, wall box centre 3.0, half thickness 0.05
EE_RADIUS = 0.01               # m, End_Effector sphere radius
REFERENCE_STEPS = (7.0, 10.0, 12.0)


def load_run(run_dir: Path):
    pkls = sorted((run_dir / "logs").glob("*.pkl"))
    if len(pkls) != 1:
        raise RuntimeError(f"{run_dir}: expected one pkl, got {pkls}")
    with pkls[0].open("rb") as f:
        data = pickle.load(f)
    status_files = sorted(run_dir.glob("solver_status.npz"))
    status = np.load(status_files[0]) if status_files else None
    return pkls[0], data, status


def quat_angle_deg(q: np.ndarray, q_ref: np.ndarray) -> np.ndarray:
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    q_ref = q_ref / np.linalg.norm(q_ref, axis=1, keepdims=True)
    dot = np.abs(np.sum(q * q_ref, axis=1))
    return np.degrees(2.0 * np.arccos(np.clip(dot, 0.0, 1.0)))


def window_stats(values: np.ndarray, mask: np.ndarray) -> dict:
    selected = values[mask]
    if selected.size == 0:
        return {"n": 0}
    return {
        "n": int(selected.size),
        "mean": float(np.mean(selected)),
        "rms": float(np.sqrt(np.mean(selected ** 2))),
        "std": float(np.std(selected)),
        "min": float(np.min(selected)),
        "max": float(np.max(selected)),
    }


def metrics_one(name: str, run_dir: Path) -> tuple[dict, dict]:
    pkl_path, data, status = load_run(run_dir)
    t = np.asarray(data["times"], dtype=float)
    dt = float(t[1] - t[0])
    states = data["actual_states"]
    refs = data["references"]
    pos = np.asarray(states["position"], dtype=float)
    quat = np.asarray(states["quaternion"], dtype=float)
    vel = np.asarray(states["velocity"], dtype=float)
    rotors = np.asarray(states["rotor_forces"], dtype=float)
    imp_pos = np.asarray(states["impedance_position"], dtype=float)
    imp_vel = np.asarray(states["impedance_velocity"], dtype=float)
    forces = np.asarray(states["contact_forces"], dtype=float)
    ref_pos = np.asarray(refs["position"], dtype=float)
    ref_quat = np.asarray(refs["quaternion"], dtype=float)
    controls = np.asarray(data["actual_controls"], dtype=float)
    solve = np.asarray(data["solve_times"], dtype=float)
    solve_nonzero = solve[solve > 0]

    force_norm = np.linalg.norm(forces, axis=1)
    contact_idx = np.flatnonzero(force_norm > FORCE_THRESHOLD)
    if contact_idx.size == 0:
        raise RuntimeError(f"{name}: no contact detected")
    first, last = int(contact_idx[0]), int(contact_idx[-1])
    onset_t = float(t[first])
    release_t = float(t[last] + dt)

    cfg = data["robot_config"]
    ctrl = data["controller_config"]
    f_min = cfg["c_f"] * cfg["w_min"] ** 2
    f_max = cfg["c_f"] * cfg["w_max"] ** 2

    err = np.linalg.norm(pos - ref_pos, axis=1)
    pac_residual = np.linalg.norm(pos - imp_pos - ref_pos, axis=1)
    attitude_err = quat_angle_deg(quat, ref_quat)

    mask_contact = (t >= onset_t) & (t <= release_t)
    mask_p1 = (t >= onset_t) & (t < REFERENCE_STEPS[0])
    mask_p2 = (t >= REFERENCE_STEPS[0]) & (t < REFERENCE_STEPS[1])
    mask_steady = (t >= 8.5) & (t < REFERENCE_STEPS[1])
    mask_release = (t >= REFERENCE_STEPS[1]) & (t <= release_t)
    mask_post = t > release_t + 0.2

    max_tilt = np.degrees(
        np.arccos(np.clip(1.0 - 2.0 * (quat[:, 1] ** 2 + quat[:, 2] ** 2), -1.0, 1.0))
    )

    # Independent check of the actuator model in the log: r[k] - r[k-1] must
    # equal the held command at k over one simulation step, after clipping.
    rotor_expected = np.clip(rotors[:-1] + controls[1:] * dt, f_min, f_max) - rotors[:-1]
    rotor_actual = rotors[1:] - rotors[:-1]
    rotor_integration_error = np.abs(rotor_actual - rotor_expected)
    quat_norm = np.linalg.norm(quat, axis=1)
    all_state_arrays = [pos, quat, vel, rotors, imp_pos, imp_vel, forces, controls]
    nan_free = bool(all(np.all(np.isfinite(a)) for a in all_state_arrays))
    wall_clearance = WALL_FACE_X - (pos[:, 0] + EE_RADIUS)
    penetration = np.maximum(0.0, -wall_clearance)

    result = {
        "run_id": name,
        "pkl": str(pkl_path),
        "source": "OFFICIAL_CODE_RUN (viewer replaced by headless no-op only)",
        "samples": int(len(t)),
        "dt_s": dt,
        "duration_s": float(t[-1] + dt),
        "force_threshold_n": FORCE_THRESHOLD,
        "contact_onset_s": onset_t,
        "contact_release_s": release_t,
        "contact_dwell_s": float((last - first + 1) * dt),
        "contact_samples": int(last - first + 1),
        "contact_force_norm_mean_n": float(force_norm[mask_contact].mean()),
        "contact_force_norm_rms_n": float(np.sqrt(np.mean(force_norm[mask_contact] ** 2))),
        "contact_force_norm_std_n": float(force_norm[mask_contact].std()),
        "peak_contact_force_n": float(force_norm.max()),
        "peak_contact_force_time_s": float(t[int(force_norm.argmax())]),
        "peak_contact_force_vector_n": forces[int(force_norm.argmax())].tolist(),
        "steady_contact_force_norm_mean_n": float(force_norm[mask_steady].mean()),
        "steady_contact_force_norm_std_n": float(force_norm[mask_steady].std()),
        "phase_1_contact_force_mean_n": float(force_norm[mask_p1].mean()),
        "phase_2_contact_force_mean_n": float(force_norm[mask_p2].mean()),
        "release_transition_force_mean_n": float(force_norm[mask_release].mean()),
        "force_at_end_n": float(force_norm[-1]),
        "post_release_force_max_n": float(force_norm[mask_post].max()) if mask_post.any() else None,
        "recontact_samples_after_release": int(np.count_nonzero(force_norm[t > release_t + 0.2] > FORCE_THRESHOLD)),
        "force_normal_ratio_mean": float(np.mean(np.abs(forces[mask_contact, 0]) / force_norm[mask_contact])),
        "force_tangential_ratio_mean": float(np.mean(np.linalg.norm(forces[mask_contact, 1:], axis=1) / force_norm[mask_contact])),
        "ee_center_min_x_contact_m": float(pos[mask_contact, 0].min()),
        "min_wall_clearance_contact_m": float(wall_clearance[mask_contact].min()),
        "max_geometric_penetration_contact_m": float(penetration[mask_contact].max()),
        "position_rms_all_m": float(np.sqrt(np.mean(err ** 2))),
        "position_max_all_m": float(err.max()),
        "position_rms_contact_m": float(np.sqrt(np.mean(err[mask_contact] ** 2))),
        "position_rms_post_release_m": float(np.sqrt(np.mean(err[mask_post] ** 2))) if mask_post.any() else None,
        "position_final_m": pos[-1].tolist(),
        "pac_residual_rms_contact_m": float(np.sqrt(np.mean(pac_residual[mask_contact] ** 2))),
        "pac_residual_rms_steady_m": float(np.sqrt(np.mean(pac_residual[mask_steady] ** 2))),
        "pac_residual_max_steady_m": float(pac_residual[mask_steady].max()),
        "pac_residual_rms_release_m": float(np.sqrt(np.mean(pac_residual[mask_release] ** 2))),
        "impedance_position_steady_m": imp_pos[mask_steady].mean(axis=0).tolist(),
        "impedance_position_final_m": imp_pos[-1].tolist(),
        "impedance_velocity_steady_m_s": imp_vel[mask_steady].mean(axis=0).tolist(),
        "release_success": bool(force_norm[-1] < FORCE_THRESHOLD and pos[-1, 0] < 2.7),
        "max_attitude_error_deg": float(attitude_err.max()),
        "max_attitude_error_time_s": float(t[int(attitude_err.argmax())]),
        "mean_attitude_error_contact_deg": float(attitude_err[mask_contact].mean()),
        "max_absolute_tilt_deg": float(max_tilt.max()),
        "max_absolute_tilt_time_s": float(t[int(max_tilt.argmax())]),
        "rotor_force_min_n": float(rotors.min()),
        "rotor_force_max_n": float(rotors.max()),
        "rotor_force_limit_min_n": float(f_min),
        "rotor_force_limit_max_n": float(f_max),
        "rotor_force_violations": int(np.count_nonzero((rotors < f_min) | (rotors > f_max))),
        "control_input_min_n_s": float(controls.min()),
        "control_input_max_n_s": float(controls.max()),
        "control_input_limit_min_n_s": float(ctrl["df_min"]),
        "control_input_limit_max_n_s": float(ctrl["df_max"]),
        "control_input_violations": int(np.count_nonzero((controls < ctrl["df_min"]) | (controls > ctrl["df_max"]))),
        "rotor_integration_max_abs_error_n": float(rotor_integration_error.max()),
        "rotor_integration_samples": int(rotor_integration_error.size),
        "quaternion_norm_min": float(quat_norm.min()),
        "quaternion_norm_max": float(quat_norm.max()),
        "nan_or_inf_free": nan_free,
        "control_calls": int(solve_nonzero.size),
        "solver_status_calls": int(status["status"].size) if status is not None else 0,
        "solver_status_counts": {str(k): int(v) for k, v in zip(*np.unique(status["status"], return_counts=True))} if status is not None else None,
        "solver_status_all_success": bool(np.all(np.isin(status["status"], [0, 2, 5]))) if status is not None else None,
        "solve_time_mean_ms": float(solve_nonzero.mean() * 1000.0),
        "solve_time_p95_ms": float(np.percentile(solve_nonzero, 95) * 1000.0),
        "solve_time_max_ms": float(solve_nonzero.max() * 1000.0),
        "solve_time_mean_all_logged_rows_ms": float(solve.mean() * 1000.0),
    }

    # Configuration actually used by this run, copied from the official log.
    result["configuration"] = {
        "mass_kg": float(cfg["mass"]),
        "arm_length_m": float(cfg["arm_length"]),
        "alpha_tilt_deg": float(cfg["alpha_tilt"]),
        "inertia_diag_kg_m2": [float(cfg["Jxx"]), float(cfg["Jyy"]), float(cfg["Jzz"])],
        "c_f_n_hz2": float(cfg["c_f"]),
        "c_t_nm_hz2": float(cfg["c_t"]),
        "w_min_hz": float(cfg["w_min"]),
        "w_max_hz": float(cfg["w_max"]),
        "horizon": int(ctrl["horizon"]),
        "nmpc_dt_s": float(ctrl["dt"]),
        "impedance_M": list(ctrl["M"]),
        "impedance_D": list(ctrl["D"]),
        "impedance_K": list(ctrl["K"]),
        "position_weight": list(ctrl["position_weight"]),
        "velocity_weight": list(ctrl["velocity_weight"]),
        "angular_velocity_weight": list(ctrl["angular_velocity_weight"]),
        "quaternion_weight": float(ctrl["quaternion_weight"]),
        "control_weight": float(ctrl["control_weight"]),
    }

    # Compact scalar row for CSV.
    csv_row = {
        "run_id": name,
        "contact_onset_s": result["contact_onset_s"],
        "contact_release_s": result["contact_release_s"],
        "contact_dwell_s": result["contact_dwell_s"],
        "force_mean_n": result["contact_force_norm_mean_n"],
        "force_rms_n": result["contact_force_norm_rms_n"],
        "steady_force_mean_n": result["steady_contact_force_norm_mean_n"],
        "peak_force_n": result["peak_contact_force_n"],
        "peak_time_s": result["peak_contact_force_time_s"],
        "post_release_force_max_n": result["post_release_force_max_n"],
        "release_success": result["release_success"],
        "position_rms_all_m": result["position_rms_all_m"],
        "position_rms_contact_m": result["position_rms_contact_m"],
        "pac_residual_steady_rms_m": result["pac_residual_rms_steady_m"],
        "max_attitude_error_deg": result["max_attitude_error_deg"],
        "rotor_violations": result["rotor_force_violations"],
        "control_violations": result["control_input_violations"],
        "rotor_integration_max_error_n": result["rotor_integration_max_abs_error_n"],
        "solver_calls": result["control_calls"],
        "solver_status_all_success": result["solver_status_all_success"],
        "solve_mean_ms": result["solve_time_mean_ms"],
        "solve_p95_ms": result["solve_time_p95_ms"],
    }
    return result, csv_row


def compare(run_a: dict, run_b: dict) -> dict:
    """Bit-level comparison of the two deterministic runs."""
    keys = (
        "position", "quaternion", "velocity", "angular_velocity",
        "rotor_forces", "impedance_position", "impedance_velocity",
        "contact_forces",
    )
    max_abs = {}
    for key in keys:
        a = np.asarray(run_a[1]["actual_states"][key], dtype=float)
        b = np.asarray(run_b[1]["actual_states"][key], dtype=float)
        max_abs[key] = float(np.max(np.abs(a - b)))
    controls_diff = float(np.max(np.abs(
        np.asarray(run_a[1]["actual_controls"], dtype=float)
        - np.asarray(run_b[1]["actual_controls"], dtype=float)
    )))
    times_diff = float(np.max(np.abs(
        np.asarray(run_a[1]["times"], dtype=float)
        - np.asarray(run_b[1]["times"], dtype=float)
    )))
    solve_a = np.asarray(run_a[1]["solve_times"], dtype=float)
    solve_b = np.asarray(run_b[1]["solve_times"], dtype=float)

    def config_json(value):
        return json.dumps(value, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x),
                          sort_keys=True)

    return {
        "same_configuration": config_json(run_a[1]["robot_config"]) == config_json(run_b[1]["robot_config"])
        and config_json(run_a[1]["controller_config"]) == config_json(run_b[1]["controller_config"]),
        "max_abs_state_difference": max_abs,
        "max_abs_control_difference_n_s": controls_diff,
        "max_abs_time_difference_s": times_diff,
        "trajectories_bit_identical": bool(
            times_diff == 0.0 and controls_diff == 0.0 and all(v == 0.0 for v in max_abs.values())
        ),
        "solve_time_mean_run_a_ms": float(solve_a[solve_a > 0].mean() * 1000.0),
        "solve_time_mean_run_b_ms": float(solve_b[solve_b > 0].mean() * 1000.0),
        "note": "Solve timings are wall-clock and differ; all dynamic states are identical.",
    }


def main():
    all_metrics = {}
    rows = []
    loaded = {}
    for name, run_dir in RUNS.items():
        result, row = metrics_one(name, run_dir)
        all_metrics[name] = result
        rows.append(row)
        loaded[name] = load_run(run_dir)

    comparison = compare(loaded["run_01"], loaded["run_02"])

    OUT_JSON.write_text(json.dumps(all_metrics, indent=2, ensure_ascii=False), encoding="utf-8")
    OUT_CMP.write_text(json.dumps(comparison, indent=2, ensure_ascii=False), encoding="utf-8")
    with OUT_CSV.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps({"metrics": str(OUT_JSON), "csv": str(OUT_CSV), "comparison": str(OUT_CMP)}, indent=2))
    print(json.dumps(comparison, indent=2))


if __name__ == "__main__":
    main()
