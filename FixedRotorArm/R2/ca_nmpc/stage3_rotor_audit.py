#!/usr/bin/env python3
"""Stage 3.1 rotor yaw authority and full allocation audit."""

import csv
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

import stage3_common as c

OUT_JSON = c.ROOT / "reports" / "Stage3_model_structure_audit.json"
OUT_CSV = c.ROOT.parent / "R2_STAGE3_ROTOR_ALLOCATION.csv"


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def feasible_yaw_range(H4, total):
    lo, hi = -0.5, 0.5
    fs = []
    for tz in np.linspace(lo, hi, 20001):
        f = np.linalg.solve(H4, np.array([total, 0.0, 0.0, tz]))
        if np.all(f >= -1e-12) and np.all(f <= 4.0 + 1e-12):
            fs.append(tz)
    if not fs:
        return None, None
    return float(min(fs)), float(max(fs))


def main():
    model, data = c.load()
    c.reset(model, data)
    base_id = model.body("base").id
    H = c.h_matrix(model, data)
    H4 = H[[2, 3, 4, 5], :]
    total = c.MASS_TOTAL * c.GRAVITY

    rank_H = int(np.linalg.matrix_rank(H))
    rank_H4 = int(np.linalg.matrix_rank(H4))
    sv_H = np.linalg.svd(H, compute_uv=False)
    sv_H4 = np.linalg.svd(H4, compute_uv=False)
    cond_H4 = float(sv_H4[0] / sv_H4[-1])
    hover_f, _, _ = c.hover_forces(model, data)
    hover_wrench = H @ hover_f
    yaw_hover_residual = float(abs(hover_wrench[5]))

    yaw_all_min = 4.0 * np.sum(np.minimum(H4[3, :], 0.0))
    yaw_all_max = 4.0 * np.sum(np.maximum(H4[3, :], 0.0))
    yaw_hover_min, yaw_hover_max = feasible_yaw_range(H4, total)

    # Independent mechanics check: actuator vs explicit mj_applyFT.
    forces = np.array([2.0, 2.2, 1.9, 2.1])
    aids = c.rotor_ids(model)
    c.reset(model, data)
    for i, f in enumerate(forces):
        data.ctrl[aids[i]] = f
        aa = int(model.actuator_actadr[aids[i]])
        if aa >= 0:
            data.act[aa] = f
    mujoco.mj_forward(model, data)
    qfrc_act = np.array(data.qfrc_actuator).copy()
    qacc_act = np.array(data.qacc).copy()
    H_act = c.h_matrix(model, data)
    wrench_calc = H_act @ forces

    c.reset(model, data)
    data.qfrc_applied[:] = 0.0
    qfrc_ft_col = np.zeros((model.nv, 1))
    for i, (aid, f) in enumerate(zip(aids, forces)):
        sid = int(model.actuator_trnid[aid, 0])
        R = np.array(data.site_xmat[sid]).reshape(3, 3)
        gear = np.array(model.actuator_gear[aid])
        force_w = f * (R @ gear[0:3])
        torque_w = f * (R @ gear[3:6])
        mujoco.mj_applyFT(
            model,
            data,
            force_w.reshape(3, 1),
            torque_w.reshape(3, 1),
            np.array(data.site_xpos[sid]).reshape(3, 1),
            base_id,
            qfrc_ft_col,
        )
    data.qfrc_applied[:] = qfrc_ft_col.ravel()
    mujoco.mj_forward(model, data)
    qfrc_ft = np.array(data.qfrc_applied).copy()
    qacc_ft = np.array(data.qacc).copy()

    # Non-negative/saturation checks.
    f_neg = np.array([-0.1, 2.0, 2.0, 2.0])
    c.reset(model, data)
    for i, f in enumerate(f_neg):
        data.ctrl[aids[i]] = f
        aa = int(model.actuator_actadr[aids[i]])
        if aa >= 0:
            data.act[aa] = f
    mujoco.mj_forward(model, data)
    neg_actual = np.array([data.actuator_force[a] for a in aids])

    report = {
        "classification": "STAGE3_MODEL_STRUCTURE_AUDIT",
        "model": str(c.MODEL_STAGE3),
        "model_sha256": sha(c.MODEL_STAGE3),
        "kappa_m": c.KAPPA_M,
        "rotor_signs": c.ROTOR_SIGNS.tolist(),
        "ct_n_per_rad2": c.CT_N_PER_RAD2,
        "omega_max_rad_s": c.OMEGA_MAX,
        "H": H.tolist(),
        "H4_Fz_tx_ty_tz": H4.tolist(),
        "rank_H": rank_H,
        "rank_H4": rank_H4,
        "singular_values_H": sv_H.tolist(),
        "singular_values_H4": sv_H4.tolist(),
        "condition_number_H4": cond_H4,
        "hover_forces_n": hover_f.tolist(),
        "hover_wrench": hover_wrench.tolist(),
        "hover_yaw_residual_nm": yaw_hover_residual,
        "yaw_all_rotors_range_nm": [float(yaw_all_min), float(yaw_all_max)],
        "yaw_at_hover_range_nm": [yaw_hover_min, yaw_hover_max],
        "actuator_vs_applyft": {
            "forces_n": forces.tolist(),
            "wrench_from_H": wrench_calc.tolist(),
            "qfrc_actuator": qfrc_act.tolist(),
            "qfrc_applyFT": qfrc_ft.tolist(),
            "qfrc_norm_diff": float(np.linalg.norm(qfrc_act - qfrc_ft)),
            "qacc_actuator": qacc_act.tolist(),
            "qacc_applyFT": qacc_ft.tolist(),
            "qacc_norm_diff": float(np.linalg.norm(qacc_act - qacc_ft)),
        },
        "negative_command_actual_forces_n": neg_actual.tolist(),
    }
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")

    rows = []
    labels = ["F_x", "F_y", "F_z", "tau_x", "tau_y", "tau_z"]
    for i, label in enumerate(labels):
        rows.append({"record": label, **{f"rotor_{j+1}": float(H[i, j]) for j in range(4)}, "unit": "N_or_Nm"})
    for key, row in [
        ("hover_force", hover_f),
        ("yaw_max_coeff", H4[3, :]),
    ]:
        rows.append({"record": key, **{f"rotor_{j+1}": float(row[j]) for j in range(4)}, "unit": "N_or_Nm_per_N"})
    with OUT_CSV.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["record", "rotor_1", "rotor_2", "rotor_3", "rotor_4", "unit"])
        w.writeheader()
        w.writerows(rows)

    print(json.dumps({
        "out": str(OUT_JSON),
        "csv": str(OUT_CSV),
        "rank_H": rank_H,
        "rank_H4": rank_H4,
        "cond_H4": cond_H4,
        "hover_yaw_residual_nm": yaw_hover_residual,
        "yaw_all_range_nm": [yaw_all_min, yaw_all_max],
        "yaw_hover_range_nm": [yaw_hover_min, yaw_hover_max],
        "qfrc_diff": float(np.linalg.norm(qfrc_act - qfrc_ft)),
        "qacc_diff": float(np.linalg.norm(qacc_act - qacc_ft)),
    }, indent=2))


if __name__ == "__main__":
    main()
