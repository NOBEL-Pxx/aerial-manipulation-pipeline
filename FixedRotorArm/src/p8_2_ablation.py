"""P8.2: C2 feedforward-limit x observer full factorial ablation."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"
OUT.mkdir(exist_ok=True)

CONFIGS = [
    {"id": "ff_limited_obs_on", "use_ff": True, "use_observer": True, "ff_max_n": 0.5, "ff_max_torque": 0.5},
    {"id": "ff_limited_obs_off", "use_ff": True, "use_observer": False, "ff_max_n": 0.5, "ff_max_torque": 0.5},
    {"id": "ff_unlimited_obs_on", "use_ff": True, "use_observer": True, "ff_max_n": 1e6, "ff_max_torque": 1e6},
    {"id": "ff_unlimited_obs_off", "use_ff": True, "use_observer": False, "ff_max_n": 1e6, "ff_max_torque": 1e6},
    {"id": "no_ff", "use_ff": False, "use_observer": False, "ff_max_n": 0.5, "ff_max_torque": 0.5},
]
DTS = [0.0025, 0.00125]


def row_of(r: dict) -> dict:
    ff = np.asarray(r["f_ff_world"], float)
    dist = np.asarray(r["dist_F_world"], float)
    nf = float(np.linalg.norm(ff))
    nd = float(np.linalg.norm(dist))
    dot = float(np.dot(ff, dist))
    return {
        "t": r["t"],
        "base_pos_err_m": r["base_pos_err_m"],
        "base_att_deg": r["base_att_deg"],
        "f_ff_pre_norm_N": r["f_ff_pre_norm_N"],
        "f_ff_norm_N": r["f_ff_norm_N"],
        "m_ff_pre_norm_Nm": r["m_ff_pre_norm_Nm"],
        "m_ff_norm_Nm": r["m_ff_norm_Nm"],
        "f_des_norm_N": r["f_des_norm_N"],
        "m_des_norm_Nm": r["m_des_norm_Nm"],
        "alloc_residual": r["alloc_residual"],
        "thrust_cmd_sum_N": float(sum(r["thrust_cmd"])),
        "thrust_actual_sum_N": float(sum(r["thrust_actual"])),
        "tau_sat": int(r["tau_sat"]),
        "motor_sat": int(r["motor_sat"]),
        "ff_clip_force": int(r["ff_clip_force"]),
        "ff_clip_torque": int(r["ff_clip_torque"]),
        "int_e_norm": r["int_e_norm"],
        "att_int_norm": r["att_int_norm"],
        "dist_F_norm_N": r["dist_F_norm_N"],
        "ff_dist_dot": dot,
        "ff_dist_cos": dot / max(1e-12, nf * nd),
        "ff_dist_ratio": nf / max(1e-12, nd),
    }


def main() -> None:
    payload = {
        "description": "C2 same initial state/gains/reference; 2x2 feedforward-limit x observer plus no-feedforward",
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
        "condition": {"arm_mass_kg": 0.55, "freq_hz": 2.0, "phase_rad": 4.19,
                      "scenario": "fast_arm", "duration_s": 3.0},
        "control_dt_s": 0.0025,
        "physical_dts": DTS,
        "configs": [],
    }
    for cfg in CONFIGS:
        cfg_out = {"config": cfg, "dts": []}
        for dt in DTS:
            s = pc.simulate("C", "fast_arm", duration=3.0, arm_mass_kg=0.55,
                            joint_freq_hz=2.0, phase=4.19, dt_phys=dt,
                            use_ff=cfg["use_ff"], use_observer=cfg["use_observer"],
                            ff_max_n=cfg["ff_max_n"], ff_max_torque=cfg["ff_max_torque"])
            log = s["_log"]
            rows = [row_of(r) for r in log]
            first_alloc_100 = next((r["t"] for r in rows if r["alloc_residual"] > 100.0), None)
            first_alloc_10x = next((r["t"] for r in rows if r["alloc_residual"] > 10.0 * rows[0]["alloc_residual"] + 1.0), None)
            first_ff_clip = next((r["t"] for r in rows if r["ff_clip_force"] or r["ff_clip_torque"]), None)
            first_motor = next((r["t"] for r in rows if r["motor_sat"]), None)
            first_tau = next((r["t"] for r in rows if r["tau_sat"]), None)
            first_att10 = next((r["t"] for r in rows if r["base_att_deg"] > 10.0), None)
            summary = {
                "dt_phys_s": dt,
                "task_success": s["task_success"],
                "task_error": s["task_error"],
                "max_base_pos_error_m": s["max_base_pos_error_m"],
                "max_base_attitude_deg": s["max_base_attitude_deg"],
                "max_alloc_residual": s["max_alloc_residual"],
                "max_f_ff_pre_norm_N": max(r["f_ff_pre_norm_N"] for r in rows),
                "max_f_ff_norm_N": max(r["f_ff_norm_N"] for r in rows),
                "max_m_ff_pre_norm_Nm": max(r["m_ff_pre_norm_Nm"] for r in rows),
                "max_m_ff_norm_Nm": max(r["m_ff_norm_Nm"] for r in rows),
                "ff_clip_fraction": float(np.mean([r["ff_clip_force"] or r["ff_clip_torque"] for r in rows])),
                "max_dist_F_norm_N": max(r["dist_F_norm_N"] for r in rows),
                "max_ff_dist_cos_abs": max(abs(r["ff_dist_cos"]) for r in rows),
                "max_ff_dist_ratio": max(r["ff_dist_ratio"] for r in rows),
                "first_alloc_residual_gt_100_s": first_alloc_100,
                "first_alloc_residual_gt_10x_s": first_alloc_10x,
                "first_ff_clip_s": first_ff_clip,
                "first_motor_sat_s": first_motor,
                "first_tau_sat_s": first_tau,
                "first_att_gt10_s": first_att10,
            }
            cfg_out["dts"].append(summary)
            csv_path = OUT / (f"P8_2_{cfg['id']}_dt{dt:.4f}".replace(".", "p") + ".csv")
            with csv_path.open("w", newline="", encoding="utf-8") as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
            print(cfg["id"], dt, s["task_success"], round(s["task_error"], 3),
                  round(s["max_base_pos_error_m"], 3), round(s["max_alloc_residual"], 1))
        payload["configs"].append(cfg_out)
    (OUT / "P8_2_ABLATION.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print("written")


if __name__ == "__main__":
    main()
