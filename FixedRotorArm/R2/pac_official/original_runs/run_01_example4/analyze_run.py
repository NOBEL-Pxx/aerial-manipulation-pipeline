"""Post-process the original PAC Example 4 log without changing the run.

All quantities are derived from the official .pkl log. No numbers are copied
from the paper.
"""
from __future__ import annotations

import json
import pickle
from pathlib import Path

import numpy as np

RUN = Path(__file__).resolve().parent
PKL = RUN / "logs" / "APhI_20261128_170252.pkl"
OUT = RUN / "metrics.json"

FORCE_THRESHOLD = 0.1  # N; end-effector force sensor is exactly zero when free


def tilt_deg(q):
    # MuJoCo quaternion is (w, x, y, z); body z-axis in world coordinates.
    w, x, y, z = q.T
    r22 = 1.0 - 2.0 * (x * x + y * y)
    return np.degrees(np.arccos(np.clip(r22, -1.0, 1.0)))


with PKL.open("rb") as f:
    d = pickle.load(f)

t = np.asarray(d["times"], dtype=float)
dt = float(t[1] - t[0])
pos = np.asarray(d["actual_states"]["position"], dtype=float)
quat = np.asarray(d["actual_states"]["quaternion"], dtype=float)
rotors = np.asarray(d["actual_states"]["rotor_forces"], dtype=float)
forces = np.asarray(d["actual_states"]["contact_forces"], dtype=float)
force_norm = np.linalg.norm(forces, axis=1)
ref_pos = np.asarray(d["references"]["position"], dtype=float)
solve = np.asarray(d["solve_times"], dtype=float)

cfg = d["robot_config"]
f_min = cfg["c_f"] * cfg["w_min"] ** 2
f_max = cfg["c_f"] * cfg["w_max"] ** 2

err = np.linalg.norm(pos - ref_pos, axis=1)
tilt = tilt_deg(quat)

contact_idx = np.flatnonzero(force_norm > FORCE_THRESHOLD)
first = int(contact_idx[0])
last = int(contact_idx[-1])
contact = slice(first, last + 1)

# The reference is zero-order hold. These windows are the actual reference
# segments, not hand-picked controller states.
windows = {
    "all": slice(0, len(t)),
    "pre_contact": slice(0, first),
    "contact": contact,
    "post_release": slice(last + 1, len(t)),
}

metrics = {
    "run": "PAC official Example 4 (original entry, headless viewer shim)",
    "pkl": str(PKL),
    "samples": int(len(t)),
    "dt_s": dt,
    "duration_s": float(t[-1] + dt),
    "force_threshold_n": FORCE_THRESHOLD,
    "contact_onset_s": float(t[first]),
    "contact_release_s": float(t[last] + dt),
    "contact_dwell_s": float((last - first + 1) * dt),
    "contact_samples": int(last - first + 1),
    "force_mean_n": float(force_norm[contact].mean()),
    "force_peak_n": float(force_norm.max()),
    "force_peak_time_s": float(t[int(force_norm.argmax())]),
    "force_at_end_n": float(force_norm[-1]),
    "force_rms_n": float(np.sqrt(np.mean(force_norm[contact] ** 2))),
    "force_rmse_vs_reference": None,
    "force_rmse_note": "No force reference is defined in Example 4; non-applicable.",
    "position_rms_all_m": float(np.sqrt(np.mean(err ** 2))),
    "position_max_all_m": float(err.max()),
    "position_rms_pre_contact_m": float(np.sqrt(np.mean(err[windows["pre_contact"]] ** 2))),
    "position_rms_contact_m": float(np.sqrt(np.mean(err[windows["contact"]] ** 2))),
    "position_rms_post_release_m": float(np.sqrt(np.mean(err[windows["post_release"]] ** 2))),
    "position_final_m": pos[-1].tolist(),
    "position_retreat_final_x_m": float(pos[-1, 0]),
    "release_success": bool(force_norm[-1] < FORCE_THRESHOLD and pos[-1, 0] < 2.7),
    "max_tilt_deg": float(tilt.max()),
    "max_tilt_time_s": float(t[tilt.argmax()]),
    "rotor_force_min_n": float(rotors.min()),
    "rotor_force_max_n": float(rotors.max()),
    "rotor_force_limit_min_n": float(f_min),
    "rotor_force_limit_max_n": float(f_max),
    "actuator_violations": int(np.count_nonzero((rotors < f_min) | (rotors > f_max))),
    "solver_status_logged": False,
    "solver_status_note": "Official log stores solve_times only; no per-step status field.",
    "solve_time_mean_ms": float(solve.mean() * 1000),
    "solve_time_p95_ms": float(np.percentile(solve, 95) * 1000),
    "solve_time_max_ms": float(solve.max() * 1000),
    "outputs": {
        "csv": sorted(str(p.name) for p in (RUN / "logs").glob("*.csv")),
        "mp4": sorted(str(p.name) for p in (RUN / "logs").glob("*.mp4")),
        "png": sorted(str(p.name) for p in (RUN / "logs").glob("*.png")),
        "pkl": sorted(str(p.name) for p in (RUN / "logs").glob("*.pkl")),
    },
}

# Contact phase detail: sample-by-sample force and reference x at key events.
events = {}
for name, idx in [("onset", first), ("release", last), ("end", len(t) - 1)]:
    events[name] = {
        "t_s": float(t[idx]),
        "x_m": float(pos[idx, 0]),
        "force_n": float(force_norm[idx]),
        "ref_x_m": float(ref_pos[idx, 0]),
    }
metrics["events"] = events

with OUT.open("w", encoding="utf-8") as f:
    json.dump(metrics, f, indent=2)
print(json.dumps(metrics, indent=2))
