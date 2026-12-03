"""P11.1 addendum: classify the first divergences without changing the
original P11.1 JSON.  Reads the step-comparison CSV produced by p11_1.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CSV = ROOT / "reports" / "P11_1_STEP_COMPARE.csv"
OUT = ROOT / "reports" / "P11_1_DIVERGENCE_SUMMARY.json"


def first(rows, key, thresh=1e-12):
    for r in rows:
        if abs(float(r[key])) > thresh:
            return r
    return None


def main():
    with CSV.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    labels = sorted({r["label"] for r in rows})
    out = {"note": "First divergence between the P9.4 exact saved-parameter replay and the P10 wrong-parameter replay."}
    for label in labels:
        rr = [r for r in rows if r["label"] == label]
        input_row = None
        for r in rr:
            if abs(float(r["d_tau_applied_max"])) > 1e-12 or abs(float(r["d_thrust_cmd_max"])) > 1e-12:
                input_row = r
                break
        q_row = first(rr, "d_q_max")
        qdd_row = first(rr, "d_qdd_max")
        state_row = None
        for r in rr:
            if any(abs(float(r[k])) > 1e-12 for k in
                   ("d_q_max", "d_qd_max", "d_qdd_max", "d_base_p_max", "d_base_v_max",
                    "d_base_omega_max")):
                state_row = r
                break
        out[label] = {
            "first_input": None if input_row is None else {
                "k": int(input_row["k"]), "t": float(input_row["t"]),
                "d_tau_applied_max": float(input_row["d_tau_applied_max"]),
                "d_thrust_cmd_max": float(input_row["d_thrust_cmd_max"]),
                "d_thrust_actual_max": float(input_row["d_thrust_actual_max"]),
            },
            "first_full_state": None if state_row is None else {
                "k": int(state_row["k"]), "t": float(state_row["t"]),
                "d_q_max": float(state_row["d_q_max"]),
                "d_base_v_max": float(state_row["d_base_v_max"]),
                "d_base_omega_max": float(state_row["d_base_omega_max"]),
            },
            "first_joint_q": None if q_row is None else {
                "k": int(q_row["k"]), "t": float(q_row["t"]), "d_q_max": float(q_row["d_q_max"]),
            },
            "first_joint_qdd": None if qdd_row is None else {
                "k": int(qdd_row["k"]), "t": float(qdd_row["t"]), "d_qdd_max": float(qdd_row["d_qdd_max"]),
            },
        }
    out["interpretation"] = (
        "For seed 23 and baseline_6param_seed_31, the applied input differs at k=0. "
        "The base velocity/angular velocity state differs at k=0 because the wrong "
        "bias is injected immediately; joint position q first differs at k=1. "
        "Therefore the first point where every state component is identical is k=-1 "
        "(pre-control); the first executed control interval already differs."
    )
    OUT.write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
