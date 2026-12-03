"""P1: explainability audit of the frozen T4 final trajectory.

Read-only with respect to CARO_Synthesis. Replays the exact T4 final control
once, produces a best-window sample table and a machine-readable audit.
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

SRC = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\CARO_Synthesis")
OUT = Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\FixedRotorArm\reports")
sys.path.insert(0, str(SRC))

import numpy as np  # noqa: E402
import s0_lib as s  # noqa: E402
import s22c_witness as wc  # noqa: E402
import s22i2d_oracle as o  # noqa: E402
import s22i2e_s3_c1 as c1  # noqa: E402
import s22i2e_t2_t3 as t  # noqa: E402

BEST_WINDOW = 460
DWELL = 60
POS_TOL = 0.020
AXIS_TOL = 5.0
CLEAR_MIN = 0.005
SIDE_MAX = 0.30
THRUST_MAX = 20.0
TILT_MAX = 35.0


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    t4 = json.loads((SRC / "s22i2e_t4.json").read_text(encoding="utf-8"))
    x = np.asarray(t4["expanded20"]["x"], float)
    model = s.load_model()
    task, _p, _r = wc.make_ref("A01")
    base = c1.baseline()
    times = np.arange(o.N_STEPS) * o.DT
    controls = t.make_controls(base, x, times, t.GROUP20)
    result = o.simulate(model, task, controls, record=True, fast=False)

    pos = np.asarray(result["pos_error_m"], float)
    axis = np.asarray(result["axis_error_deg"], float)
    clear = np.asarray(result["clear_m"], float)
    py = np.asarray(result["py_m"], float)
    ncon = np.asarray(result["ncon"], int)
    u = np.asarray(result["history"]["u"], float).reshape(-1, 4, 3)
    thrust = np.linalg.norm(u, axis=2)
    tilt = np.degrees(np.arccos(np.clip(u[:, :, 2] / np.maximum(1e-12, thrust), -1, 1)))

    w0, w1 = BEST_WINDOW, BEST_WINDOW + DWELL
    iw_pos = int(np.argmax(pos[w0:w1])) + w0
    iw_axis = int(np.argmax(axis[w0:w1])) + w0
    iw_clear = int(np.argmin(clear[w0:w1])) + w0
    iw_side = int(np.argmax(np.abs(py[w0:w1]))) + w0
    global_side = int(np.argmax(np.abs(py)))
    global_clear = int(np.argmin(clear))
    global_pos = int(np.argmax(pos))
    global_axis = int(np.argmax(axis))

    def at(i: int) -> dict:
        return {
            "index": i,
            "time_s": i * o.DT,
            "pos_error_mm": float(1000 * pos[i]),
            "axis_error_deg": float(axis[i]),
            "clear_mm": float(1000 * clear[i]),
            "py_m": float(py[i]),
            "ncon": int(ncon[i]),
            "thrust_N": [float(z) for z in thrust[i]],
            "tilt_deg": [float(z) for z in tilt[i]],
            "pos_ratio": float(pos[i] / POS_TOL),
            "axis_ratio": float(axis[i] / AXIS_TOL),
            "task_violation": float(max(pos[i] / POS_TOL, axis[i] / AXIS_TOL) - 1.0),
            "side_excess_m": float(max(0.0, abs(py[i]) - SIDE_MAX)),
            "clear_excess_mm": float(max(0.0, CLEAR_MIN - clear[i]) * 1000),
            "thrust_excess_N": float(max(0.0, thrust[i].max() - THRUST_MAX)),
            "tilt_excess_deg": float(max(0.0, tilt[i].max() - TILT_MAX)),
        }

    # Per-rotor limit indices; exact limit tolerance is 1e-6.
    limit_hits = {}
    for i in range(4):
        ti = np.where(thrust[:, i] >= THRUST_MAX - 1e-6)[0].tolist()
        ai = np.where(tilt[:, i] >= TILT_MAX - 1e-6)[0].tolist()
        limit_hits[f"rotor_{i}"] = {
            "max_thrust_N": float(thrust[:, i].max()),
            "max_tilt_deg": float(tilt[:, i].max()),
            "thrust_limit_indices": ti,
            "tilt_limit_indices": ai,
        }

    # Best-window normalized task violation.
    v_best = max(
        max(pos[w0:w1]) / POS_TOL,
        max(axis[w0:w1]) / AXIS_TOL,
    ) - 1.0

    rows = []
    for i in range(w0, w1):
        rows.append({
            "index": i,
            "time_s": i * o.DT,
            "pos_error_mm": 1000 * pos[i],
            "axis_error_deg": axis[i],
            "clear_mm": 1000 * clear[i],
            "py_m": py[i],
            "ncon": int(ncon[i]),
            "pos_over_threshold": max(0.0, pos[i] / POS_TOL - 1.0),
            "axis_over_threshold": max(0.0, axis[i] / AXIS_TOL - 1.0),
            "task_violation": max(pos[i] / POS_TOL, axis[i] / AXIS_TOL) - 1.0,
            "rotor_thrust_N": thrust[i].tolist(),
            "rotor_tilt_deg": tilt[i].tolist(),
        })
    with (OUT / "S2_2I2E_T4_BEST_WINDOW.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    # Sensitivity of task violation to measurable constraint variables inside the window.
    abs_py = np.abs(py[w0:w1])
    vv = np.maximum(pos[w0:w1] / POS_TOL, axis[w0:w1] / AXIS_TOL)
    corr = {}
    for name, arr in {
        "abs_py": abs_py,
        "clear_m": clear[w0:w1],
        "max_thrust": thrust[w0:w1].max(axis=1),
        "max_tilt": tilt[w0:w1].max(axis=1),
        "ncon": ncon[w0:w1].astype(float),
    }.items():
        corr[name] = float(np.corrcoef(vv, arr)[0, 1]) if np.std(arr) > 0 else None

    audit = {
        "stage": "P1_T4_explainability_audit",
        "certified": False,
        "source_t4": str(SRC / "s22i2e_t4.json"),
        "source_states_csv": str(SRC / "s22i2e_t4_states.csv"),
        "best_window": BEST_WINDOW,
        "window_indices": [w0, w1 - 1],
        "window_time_s": [w0 * o.DT, (w1 - 1) * o.DT],
        "window_task_violation": float(v_best),
        "window_samples": DWELL,
        "window_peak": {
            "max_pos": at(iw_pos),
            "max_axis": at(iw_axis),
            "min_clear": at(iw_clear),
            "max_abs_side": at(iw_side),
        },
        "global_peak": {
            "max_pos": at(global_pos),
            "max_axis": at(global_axis),
            "min_clear": at(global_clear),
            "max_abs_side": at(global_side),
        },
        "limit_hits": limit_hits,
        "limit_times": sorted({i for h in limit_hits.values() for i in h["thrust_limit_indices"] + h["tilt_limit_indices"]}),
        "limit_overlap_with_best_window": bool(any(
            w0 <= i < w1
            for h in limit_hits.values()
            for i in h["thrust_limit_indices"] + h["tilt_limit_indices"]
        )),
        "side_closest": {
            "global": at(global_side),
            "window": at(iw_side),
        },
        "wall_closest": {
            "global": at(global_clear),
            "window": at(iw_clear),
        },
        "task_constraint_relation": {
            "task_violation_is": "max(pos/20mm, axis/5deg) - 1 over the window",
            "hard_safety_checks": {
                "min_clear_mm": float(1000 * clear.min()),
                "min_clear_index": global_clear,
                "max_abs_side_m": float(np.max(np.abs(py))),
                "max_abs_side_index": global_side,
                "contact_steps": int(np.sum(ncon > 0)),
                "max_thrust_N": float(thrust.max()),
                "max_tilt_deg": float(tilt.max()),
            },
            "window_constraint_status": {
                "min_clear_mm": float(1000 * clear[w0:w1].min()),
                "max_abs_side_m": float(np.max(np.abs(py[w0:w1]))),
                "contact_steps": int(np.sum(ncon[w0:w1] > 0)),
                "max_thrust_N": float(thrust[w0:w1].max()),
                "max_tilt_deg": float(tilt[w0:w1].max()),
            },
            "window_correlation_task_vs": corr,
        },
        "direct_evidence": [
            "The best window is 460-519; its normalized task violation is driven by axis error at 519 (5.324071 deg) and position error at 460 (21.289683 mm).",
            "The exact thrust-limit hits are rotor 0 at indices 370,371,372; exact tilt-limit hits are rotor 1 at 371,372,373 and rotor 3 at 371.",
            "No exact thrust/tilt limit index lies inside the best window 460-519; therefore saturation in the window is not a direct explanation of the window residual.",
            "Global minimum wall clearance is 6.901508 mm at index 285; global maximum absolute lateral offset is 0.298951861 m at index 392; neither is inside the best window.",
            "There are zero contact samples in the whole 561-step replay.",
            "Within the best window, wall clearance remains >= 7.558877 mm, maximum absolute lateral offset is 0.298338340 m, and ncon is 0 throughout.",
        ],
        "inference_only": [
            "The earlier 370-373 saturation may change the base/arm state that later produces the 460-519 residual; this is a trajectory-causal hypothesis, not a measured direct cause.",
            "The 392 lateral peak and 285 wall minimum are outside the task window; they constrain safety but do not directly explain the window's position/axis residual.",
            "The relative importance of attitude-parameterization versus closed-loop authority is inferred from the T4 optimization history, not established by P1 alone.",
            "No physical infeasibility claim follows from this audit; only the measured local failure structure is reported.",
        ],
        "semantic_guards": {
            "normalized_violation_is_not_completion_rate": True,
            "local_failure_is_not_global_physical_infeasibility": True,
            "continuous_time_certificate": False,
        },
        "replay_check": {
            "samples": int(len(pos)),
            "final_pos_mm": float(1000 * pos[-1]),
            "final_axis_deg": float(axis[-1]),
            "min_clear_mm": float(1000 * clear.min()),
            "max_abs_side_m": float(np.max(np.abs(py))),
            "contact_steps": int(np.sum(ncon > 0)),
            "max_thrust_N": float(thrust.max()),
            "max_tilt_deg": float(tilt.max()),
            "legacy_task_success": bool(result["task_predicates_ok"]),
        },
    }
    (OUT / "S2_2I2E_T4_EXPLAINABILITY.json").write_text(
        json.dumps(audit, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps({
        "window": [w0, w1 - 1],
        "v": v_best,
        "max_pos": audit["window_peak"]["max_pos"]["pos_error_mm"],
        "max_axis": audit["window_peak"]["max_axis"]["axis_error_deg"],
        "limits": audit["limit_times"],
        "limit_overlap": audit["limit_overlap_with_best_window"],
        "side_global": audit["global_peak"]["max_abs_side"]["index"],
        "wall_global": audit["global_peak"]["min_clear"]["index"],
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
