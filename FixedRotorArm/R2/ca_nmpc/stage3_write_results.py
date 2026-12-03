import csv
import json
import pickle
from pathlib import Path

import numpy as np

CA = Path("/root/r2/ca")
R2 = Path("/root/r2")

CASES = {
    "G1-A": ("runs/stage3/G1-A.pkl", "EE_COST_ENABLED"),
    "G1-B": ("runs/stage3/G1-B.pkl", "EE_COST_ENABLED"),
    "G1-C": ("runs/stage3/G1-C.pkl", "EE_COST_DISABLED_NO_EE_REFERENCE"),
}


def att_deg(q):
    w = max(0.0, min(1.0, abs(float(q[0]))))
    return float(np.degrees(2 * np.arccos(w)))


rows = []
for case, (rel, variant) in CASES.items():
    d = pickle.load(open(CA / rel, "rb"))
    s = d["summary"]
    rows.append({
        "case": case,
        "nmpc_variant": variant,
        "duration_s": s["duration_s"],
        "pass": s["pass"],
        "max_pos_err_m": s["max_pos_err_m"],
        "final_pos_err_m": s["final_pos_err_m"],
        "tail_pos_rmse_m": s["tail_pos_rmse_m"],
        "max_att_deg": s["max_att_deg"],
        "final_joint_err_rad": s["final_joint_err_rad"],
        "max_rotor_force_n": s["max_rotor_force_n"],
        "motor_saturation_samples": s["motor_saturation_samples"],
        "nmpc_fail_samples": s["nmpc_fail_samples"],
        "allocation_residual_max": s["allocation_residual_max"],
        "base_drift_max_m": s["base_drift_max_m"],
        "diverged": s["diverged"],
        "all_finite": s["all_finite"],
        "wall_time_s": s["wall_time_s"],
        "threshold_max_pos_m": s["thresholds"]["max_pos_err_m"],
        "threshold_final_pos_m": s["thresholds"]["final_pos_err_m"],
        "threshold_att_deg": s["thresholds"]["max_att_deg"],
    })

with (R2 / "R2_STAGE3_G1_RESULTS.csv").open("w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)

# First-failure trace from the retained EE-enabled G1-C failure run.
d = pickle.load(open(CA / "runs/stage3/G1-C_EE_FAIL.pkl", "rb"))
logs = d["logs"]
first = None
for i, row in enumerate(logs):
    pe = float(np.linalg.norm(np.array(row["p"]) - np.array(row["p_ref"])))
    ad = att_deg(row["q"])
    if ad > 12.0 or row["motor_saturation"] > 0 or pe > 0.12:
        first = i
        break

if first is None:
    first = len(logs) - 1

trace_rows = []
for i in range(max(0, first - 5), min(len(logs), first + 6)):
    row = logs[i]
    pe = float(np.linalg.norm(np.array(row["p"]) - np.array(row["p_ref"])))
    trace_rows.append({
        "case": "G1-C_EE_COST_FAIL",
        "sample_index": i,
        "time_s": round(float(row["t"]), 3),
        "p_x": float(row["p"][0]), "p_y": float(row["p"][1]), "p_z": float(row["p"][2]),
        "pref_x": float(row["p_ref"][0]), "pref_y": float(row["p_ref"][1]), "pref_z": float(row["p_ref"][2]),
        "att_deg": att_deg(row["q"]),
        "pos_err_m": pe,
        "motor_saturation": int(row["motor_saturation"]),
        "allocation_residual_norm": float(np.linalg.norm(row["allocation_residual"])),
        "nmpc_ok": bool(row["nmpc_ok"]),
        "event": "FIRST_ANOMALY" if i == first else "",
    })

with (R2 / "R2_STAGE3_FIRST_FAILURE_TRACE.csv").open("w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(trace_rows[0]))
    w.writeheader()
    w.writerows(trace_rows)

# G2 status ledger: no contact estimator was implemented in Stage 3.
g2_rows = [
    {"gate": "G2", "metric": "CONTACT_ESTIMATION_PASS", "status": "NOT_RUN",
     "value": "", "unit": "", "evidence": "R2_STAGE3_G2_RESULTS.csv",
     "note": "paper Eq (11) external force estimator not implemented"},
    {"gate": "G2", "metric": "FORCE_TRACKING_PASS", "status": "NOT_RUN",
     "value": "", "unit": "", "evidence": "R2_STAGE3_G2_RESULTS.csv",
     "note": "no 1 N normal-force tracking loop"},
    {"gate": "G2", "metric": "CONTACT_RELEASE_PASS", "status": "NOT_RUN",
     "value": "", "unit": "", "evidence": "R2_STAGE3_G2_RESULTS.csv",
     "note": "no approach/contact/retreat state machine executed"},
    {"gate": "G2", "metric": "FULL_G2_TASK_PASS", "status": "NOT_RUN",
     "value": "", "unit": "", "evidence": "R2_STAGE3_G2_RESULTS.csv",
     "note": "blocked by missing force estimator and contact-aware NMPC constraints"},
    {"gate": "G2", "metric": "BLOCKER", "status": "IMPLEMENTATION_BLOCKED",
     "value": "EXTERNAL_FORCE_ESTIMATOR_NOT_IMPLEMENTED", "unit": "",
     "evidence": "R2_STAGE3_NMPC_IMPLEMENTATION.md",
     "note": "G2 was not started; G1 engineering tests are complete"},
]
with (R2 / "R2_STAGE3_G2_RESULTS.csv").open("w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=list(g2_rows[0]))
    w.writeheader()
    w.writerows(g2_rows)

print(json.dumps({"g1_rows": rows, "first_failure_index": first,
                  "first_failure_time": logs[first]["t"]}, indent=2))
