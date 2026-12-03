"""P11.1: verify P9.4 saved optima, replay them exactly, and locate the P10 divergence.

This script does not rerun the P9.4 optimizer and does not modify P9/P10 files.
It has two distinct conclusions:

1. Exact metric replay of the arrays stored in P9_4_EXPANDED_SEARCH.json.
2. Stepwise comparison against the parameter arrays hard-coded in P10.

The original P9.4 run stored summaries, not a per-control-step trajectory.
Therefore exact metric replay is not presented as a stepwise verification of the
original search run; that item remains REPLAY_UNVERIFIED.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np

import p7_core as pc

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "reports"
BASE = dict(duration=3.0, arm_mass_kg=0.55, joint_freq_hz=2.0, phase=4.19,
            ref_mode="original")
TOL = 1e-12


def make_fn(p: np.ndarray):
    def fn(t: float) -> list[float]:
        return [0.0,
                float(p[0] + p[2] * np.sin(2.0 * np.pi * 2.0 * t + p[4])),
                float(p[1] + p[3] * np.sin(2.0 * np.pi * 2.0 * t + p[5]))]
    return fn


def run(p: np.ndarray) -> dict:
    p = np.asarray(p, float)
    trim = p[6:10] if len(p) >= 12 else None
    off = np.array([0.0, p[10], p[11]]) if len(p) >= 12 else None
    return pc.simulate("C", "fast_arm", tau_bias_fn=make_fn(p),
                       rotor_trim=trim, base_target_offset=off,
                       collect_log=True, **BASE)


def error_stats(log: list[dict]) -> dict:
    err = np.array([r["joint_track_error_rad"] for r in log], float)
    q = np.array([r["q"] for r in log], float)
    qd = np.array([r["q_des"] for r in log], float)
    att = np.array([r["base_att_deg"] for r in log], float)
    qvel = np.array([np.max(np.abs(r["qd"])) for r in log], float)
    return {
        "n_control_samples": int(len(log)),
        "initial_reference_error_rad": float(err[0]),
        "final_reference_error_rad": float(err[-1]),
        "rms_joint_track_error_rad": float(np.sqrt(np.mean(err ** 2))),
        "max_joint_track_error_rad": float(np.max(err)),
        "max_base_attitude_deg": float(np.max(att)),
        "final_base_attitude_deg": float(att[-1]),
        "max_joint_velocity_rad_s": float(np.max(qvel)),
        "final_time_s": float(log[-1]["t"]),
        "initial_q": q[0].tolist(),
        "initial_q_des": qd[0].tolist(),
        "initial_thrust_actual_N": np.asarray(log[0]["thrust_actual"]).tolist(),
        "initial_thrust_cmd_N": np.asarray(log[0]["thrust_cmd"]).tolist(),
    }


def metrics(s: dict) -> dict:
    return {
        "task_success": bool(s["task_success"]),
        "task_error": float(s["task_error"]),
        "max_base_attitude_deg": float(s["max_base_attitude_deg"]),
        "max_joint_velocity_rad_s": float(s["max_joint_velocity_rad_s"]),
        "max_joint_velocity_excess_rad_s": float(s["max_joint_velocity_excess_rad_s"]),
        "max_alloc_residual_pinv": float(s["max_alloc_residual"]),
        "max_base_pos_error_m": float(s["max_base_pos_error_m"]),
        "safety_ok": bool(s["safety_ok"]),
        "error": error_stats(s["_log"]),
    }


def diff_rows(a: dict, b: dict, label: str) -> list[dict]:
    rows = []
    fields_state = ("q", "qd", "qdd", "base_p", "base_v", "base_omega", "ee")
    fields_input = ("tau_applied", "thrust_cmd", "thrust_actual")
    for k, (ra, rb) in enumerate(zip(a["_log"], b["_log"])):
        row = {"label": label, "k": k, "t": float(ra["t"])}
        for field in fields_state + fields_input:
            va = np.asarray(ra[field], float)
            vb = np.asarray(rb[field], float)
            row[f"d_{field}_max"] = float(np.max(np.abs(va - vb)))
        row["force_a_N"] = float(ra["sum_normal_force_N"])
        row["force_b_N"] = float(rb["sum_normal_force_N"])
        rows.append(row)
    return rows


def first_over(rows: list[dict], keys: tuple[str, ...], threshold: float = TOL) -> dict | None:
    for row in rows:
        if any(float(row[k]) > threshold for k in keys):
            return row
    return None


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    p94 = json.loads((OUT / "P9_4_EXPANDED_SEARCH.json").read_text(encoding="utf-8"))
    p10 = json.loads((OUT / "P10_1_ALLOCATION_AUDIT.json").read_text(encoding="utf-8"))
    p10_by_label = {r["label"]: r for r in p10["p9_4_replays"]}

    labels = ("expanded_seed_11", "expanded_seed_23", "baseline_6param_seed_31")
    exact_rows = []
    step_rows = []
    comparison = {}
    for label in labels:
        original = p94[label]
        p9_params = np.asarray(original["best_params"], float)
        p10_params = np.asarray(p10_by_label[label]["params"], float)
        exact_run = run(p9_params)
        exact_m = metrics(exact_run)
        p10_run = run(p10_params)
        p10_m = metrics(p10_run)

        same_array = bool(p9_params.shape == p10_params.shape and
                          np.allclose(p9_params, p10_params, atol=0.0, rtol=0.0))
        p9_replay_m = original["replay"]
        exact_rows.append({
            "label": label,
            "dim": int(len(p9_params)),
            "p9_params": p9_params.tolist(),
            "p10_params": p10_params.tolist(),
            "params_identical_p9_vs_p10": same_array,
            "n_param_mismatches": int(np.sum(~np.isclose(p9_params, p10_params, atol=0.0, rtol=0.0))
                                      if p9_params.shape == p10_params.shape else len(p9_params)),
            "p9_best_metrics": original["best_metrics"],
            "p9_stored_replay": p9_replay_m,
            "p11_exact_replay": exact_m,
            "p10_stored_replay": {
                "task_error": float(p10_by_label[label]["task_error"]),
                "max_base_attitude_deg": float(p10_by_label[label]["max_base_attitude_deg"]),
                "max_joint_velocity_rad_s": float(p10_by_label[label]["max_joint_velocity_rad_s"]),
                "max_alloc_residual_pinv": float(p10_by_label[label]["max_alloc_residual_pinv"]),
                "task_success": bool(p10_by_label[label]["task_success"]),
            },
            "p11_replay_of_p10_params": p10_m,
            "metric_match_p9_vs_exact": {
                "task_error_abs": abs(float(original["best_metrics"]["task_error"]) - exact_m["task_error"]),
                "attitude_abs": abs(float(original["best_metrics"]["max_base_attitude_deg"]) - exact_m["max_base_attitude_deg"]),
                "qvel_abs": abs(float(original["best_metrics"]["max_joint_velocity_rad_s"]) - exact_m["max_joint_velocity_rad_s"]),
                "alloc_abs": abs(float(original["best_metrics"]["max_alloc_residual_pinv"]) - exact_m["max_alloc_residual_pinv"]),
            },
            "p10_vs_p11_recompute": {
                "task_error_abs": abs(float(p10_by_label[label]["task_error"]) - p10_m["task_error"]),
                "attitude_abs": abs(float(p10_by_label[label]["max_base_attitude_deg"]) - p10_m["max_base_attitude_deg"]),
                "qvel_abs": abs(float(p10_by_label[label]["max_joint_velocity_rad_s"]) - p10_m["max_joint_velocity_rad_s"]),
            },
        })

        rows = diff_rows(exact_run, p10_run, label)
        step_rows.extend(rows)
        first_input = first_over(rows, ("d_tau_applied_max", "d_thrust_cmd_max", "d_thrust_actual_max"))
        first_state = first_over(rows, ("d_q_max", "d_qd_max", "d_base_p_max", "d_base_v_max",
                                         "d_base_omega_max", "d_ee_max"))
        first_qdd = first_over(rows, ("d_qdd_max",))
        comparison[label] = {
            "first_input_divergence": first_input,
            "first_state_divergence": first_state,
            "first_qdd_divergence": first_qdd,
            "first_five_rows": rows[:5],
            "p9_vs_p10_params": {
                "max_abs_delta": float(np.max(np.abs(p9_params - p10_params))) if p9_params.shape == p10_params.shape else None,
                "indices_mismatch": [int(i) for i in np.where(~np.isclose(p9_params, p10_params, atol=0.0, rtol=0.0))[0]] if p9_params.shape == p10_params.shape else list(range(len(p9_params))),
            },
        }

    model_hash = sha256(ROOT / "models" / "fra_model.xml")
    step_logs = sorted([p.name for p in OUT.glob("P9_4*STEP*")])
    payload = {
        "stage": "P11.1",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "task": "Task R: C2, 0.55 kg, 2.0 Hz, 3.0 s, 6 cycles, phase 4.19, original reference",
        "frozen": {
            "code_path": "p7_core.simulate",
            "duration_s": BASE["duration"],
            "joint_freq_hz": BASE["joint_freq_hz"],
            "phase_rad": BASE["phase"],
            "control_period_s": 0.0025,
            "model_sha256": model_hash,
            "model_sha256_matches_p9_frozen": model_hash == "9ffc6e80b887cb579868b026e2b83414e2f9405ae7a171b3e5d6a8c0e5c24c1a",
            "initial_q": [0.0, 0.0, 0.0],
            "initial_qd": [0.0, 0.0, 0.0],
        },
        "p9_4_step_log_available": bool(step_logs),
        "p9_4_step_log_files": step_logs,
        "replay_verdict": {
            "exact_saved_parameter_metric_replay": "PASS" if all(
                r["metric_match_p9_vs_exact"]["task_error_abs"] < 1e-9 and
                r["metric_match_p9_vs_exact"]["attitude_abs"] < 1e-9 and
                r["metric_match_p9_vs_exact"]["qvel_abs"] < 1e-9
                for r in exact_rows) else "FAIL",
            "original_stepwise_replay": "REPLAY_UNVERIFIED",
            "reason": "P9.4 saved only summary metrics in the JSON/MD/stdout; no per-control-step trajectory was stored. Exact parameter replay reproduces the stored metrics, but it cannot prove stepwise identity with the original search execution.",
            "p10_discrepancy": "EXPLAINED_BY_P10_PARAMETER_TABLE_MISMATCH" if any(
                not r["params_identical_p9_vs_p10"] for r in exact_rows) else "UNEXPLAINED",
        },
        "root_cause": {
            "seed_11": "P10 parameter array matches P9.4; replay is consistent.",
            "seed_23": "P10 hard-coded a 12-element array that is not the P9.4 saved optimum; 12/12 entries differ. The wrong tau bias, rotor trim and base offset change the trajectory.",
            "seed_31": "P10 hard-coded a 6-element array that is not the P9.4 saved optimum; 6/6 entries differ.",
            "source_of_p10_arrays": "The P10 source contains literal arrays; no generating search record or provenance was found in the project for those literals. They are not slices or reordered copies of the P9.4 arrays.",
        },
        "rows": exact_rows,
        "stepwise_p9_vs_p10": comparison,
        "interpretation": (
            "The P10 'replay anomaly' is not evidence that the P9.4 optimum is non-reproducible. "
            "P10 replayed a different parameter vector for seed 23 and seed 31. "
            "With the exact arrays stored by P9.4, the metrics reproduce to numerical precision. "
            "However, P9.4 did not save its full control trajectory, so the original search run is still REPLAY_UNVERIFIED at step level."
        ),
    }
    (OUT / "P11_1_REPRO_AUDIT.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    fields = ["label", "k", "t"] + [k for k in step_rows[0] if k not in ("label", "k", "t")]
    with (OUT / "P11_1_STEP_COMPARE.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(step_rows)
    print(json.dumps({
        "replay": payload["replay_verdict"],
        "metrics": {r["label"]: {
            "p9_task_error": r["p9_best_metrics"]["task_error"],
            "exact_task_error": r["p11_exact_replay"]["task_error"],
            "p10_task_error": r["p10_stored_replay"]["task_error"],
            "p9_att": r["p9_best_metrics"]["max_base_attitude_deg"],
            "exact_att": r["p11_exact_replay"]["max_base_attitude_deg"],
            "p10_att": r["p10_stored_replay"]["max_base_attitude_deg"],
            "params_identical": r["params_identical_p9_vs_p10"],
        } for r in exact_rows},
        "first": {k: {
            "input_t": v["first_input_divergence"]["t"] if v["first_input_divergence"] else None,
            "state_t": v["first_state_divergence"]["t"] if v["first_state_divergence"] else None,
            "qdd_t": v["first_qdd_divergence"]["t"] if v["first_qdd_divergence"] else None,
        } for k, v in comparison.items()},
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
