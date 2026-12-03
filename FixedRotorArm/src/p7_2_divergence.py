"""P7.2: fixed-state, fixed-controller, fixed-reference time-step halving.

The goal is attribution, not a new controller. Every run uses the same initial
state and reference; only the physics step (and thus substeps per 2.5 ms control
period) changes.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import p7_core as pc
import fra_lib as fl

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

CASES = [
    {"id": "A_080kg_2p0Hz", "mode": "A", "arm_mass_kg": 0.80, "freq_hz": 2.0, "phase_rad": 0.0},
    {"id": "C_055kg_2p0Hz", "mode": "C", "arm_mass_kg": 0.55, "freq_hz": 2.0, "phase_rad": 4.19},
    {"id": "A_065kg_2p5Hz", "mode": "A", "arm_mass_kg": 0.65, "freq_hz": 2.5, "phase_rad": 0.7},
]
DTS = [0.0025, 0.00125, 0.000625, 0.0003125]
LOG_FIELDS = ["t", "base_pos_err_m", "base_att_deg", "thrust_cmd", "thrust_actual",
              "tau_cmd", "q", "qd", "q_des", "ee_speed_m_s", "energy_J",
              "constraint_norm", "max_normal_force_N", "max_penetration_m",
              "joint_track_error_rad", "motor_sat", "tau_sat"]


def write_csv(path: Path, log: list[dict]) -> None:
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "base_x", "base_y", "base_z", "base_pos_err_m", "base_att_deg",
                    "thrust0_cmd", "thrust1_cmd", "thrust2_cmd", "thrust3_cmd",
                    "thrust0_actual", "thrust1_actual", "thrust2_actual", "thrust3_actual",
                    "tau0", "tau1", "tau2", "q0", "q1", "q2", "qd0", "qd1", "qd2",
                    "qd0_des", "qd1_des", "qd2_des", "ee_speed_m_s", "energy_J",
                    "constraint_norm", "max_normal_force_N", "max_penetration_m",
                    "joint_track_error_rad", "motor_sat", "tau_sat"])
        for r in log:
            w.writerow([
                r["t"], *r["base_p"], r["base_pos_err_m"], r["base_att_deg"],
                *r["thrust_cmd"], *r["thrust_actual"], *r["tau_cmd"],
                *r["q"], *r["qd"], *r["qd_des"], r["ee_speed_m_s"], r["energy_J"],
                r["constraint_norm"], r["max_normal_force_N"], r["max_penetration_m"],
                r["joint_track_error_rad"], int(r["motor_sat"]), int(r["tau_sat"]),
            ])


def event_chain(log: list[dict]) -> list[dict]:
    def first(pred, name, key):
        for r in log:
            if pred(r):
                return {"time_s": float(r["t"]), "event": name, "value": r.get(key)}
        return None
    events = [
        first(lambda r: r["motor_sat"], "first_motor_saturation", "thrust_cmd"),
        first(lambda r: r["tau_sat"], "first_joint_torque_saturation", "tau_cmd"),
        first(lambda r: r["qvel_excess"] > 0.0, "first_joint_speed_over_8rad_s", "qvel_excess"),
        first(lambda r: r["base_att_deg"] > 10.0, "first_attitude_over_10deg", "base_att_deg"),
        first(lambda r: r["base_att_deg"] > 45.0, "first_attitude_over_45deg", "base_att_deg"),
        first(lambda r: r["base_pos_err_m"] > 0.10, "first_base_error_over_0p1m", "base_pos_err_m"),
        first(lambda r: r["base_pos_err_m"] > 0.50, "first_base_error_over_0p5m", "base_pos_err_m"),
        first(lambda r: r["base_pos_err_m"] > 1.00, "first_base_error_over_1p0m", "base_pos_err_m"),
        first(lambda r: abs(r["base_p"][2] - 1.6) > 0.5, "first_vertical_error_over_0p5m", "base_p"),
    ]
    return sorted([e for e in events if e is not None], key=lambda e: e["time_s"])


def main() -> None:
    results = []
    for case in CASES:
        case_runs = []
        for dt in DTS:
            r = pc.simulate(case["mode"], "fast_arm", duration=3.0, arm_mass_kg=case["arm_mass_kg"],
                            joint_freq_hz=case["freq_hz"], phase=case["phase_rad"],
                            dt_phys=dt, collect_log=True)
            log = r.pop("_log")
            csv_path = OUT / ("P7_2_" + case["id"] + "_dt" + str(dt).replace(".", "p") + ".csv")
            write_csv(csv_path, log)
            chain = event_chain(log)
            r["event_chain"] = chain
            r["csv"] = csv_path.name
            r["integrator"] = "implicitfast"
            r["rotor_state_update_period_s"] = fl.DT
            r["physics_substeps_per_control"] = int(round(fl.DT / dt))
            r["max_thrust_cmd_N"] = float(max(max(x) for x in (row["thrust_cmd"] for row in log)))
            r["max_thrust_actual_N"] = float(max(max(x) for x in (row["thrust_actual"] for row in log)))
            r["max_tau_abs_Nm"] = float(max(max(abs(x) for x in row["tau_cmd"]) for row in log))
            r["max_energy_J"] = float(max(row["energy_J"] for row in log))
            r["min_energy_J"] = float(min(row["energy_J"] for row in log))
            r["max_constraint_norm"] = float(max(row["constraint_norm"] for row in log))
            r["first_loss_time_s"] = r["first_events_s"].get("first_pos_loss")
            r["final_z_m"] = float(log[-1]["base_p"][2])
            r["final_base_pos"] = log[-1]["base_p"]
            case_runs.append(r)
            print(case["id"], dt, "done", flush=True)
        results.append({"case": case, "runs": case_runs})

    # Simple attribution aids: compare max position error and first-loss time across dt.
    comparisons = []
    for item in results:
        runs = item["runs"]
        comparisons.append({
            "case_id": item["case"]["id"],
            "dt_list": [r["dt_phys_s"] for r in runs],
            "max_base_error_m": [r["max_base_pos_error_m"] for r in runs],
            "first_pos_loss_s": [r["first_loss_time_s"] for r in runs],
            "final_z_m": [r["final_z_m"] for r in runs],
            "max_joint_velocity_rad_s": [r["max_joint_velocity_rad_s"] for r in runs],
            "max_constraint_norm": [r["max_constraint_norm"] for r in runs],
            "max_energy_J": [r["max_energy_J"] for r in runs],
            "motor_sat_fraction": [r["thrust_sat_fraction"] for r in runs],
            "joint_sat_fraction": [r["joint_sat_fraction"] for r in runs],
        })
    out = {
        "stage": "P7.2_numerical_divergence_attribution",
        "contract": "Same initial state, controller, reference, control period; only physics dt halved. MuJoCo only; not PX4 native.",
        "cases": results,
        "comparisons": comparisons,
        "attribution_note": [
            "If the same event chain and saturation pattern persists while dt is halved, the drift is not merely a coarse-step artifact.",
            "If drift/onset changes strongly with dt while command-time saturation is unchanged, numerical integration remains a candidate contributor.",
            "This test does not prove a physical-hardware failure mechanism.",
        ],
    }
    (OUT / "P7_NUMERICAL_ATTRIBUTION.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
