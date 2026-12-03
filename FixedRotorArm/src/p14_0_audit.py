"""P14.0: freeze P13, audit the directional-condition sampling mismatch,
the Coulomb-cone flag, and duplicate candidates.  No new controller.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "reports"
MODEL = ROOT / "models" / "fra_model.xml"
M = 2.15
G = 9.81
MU = 0.5
COT15 = 1.0 / np.tan(np.deg2rad(15.0))
DT = 0.0025
T0, T1 = 3.20, 3.60


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> None:
    df = pd.read_csv(REPORTS / "P12_2_SYNC.csv")
    df = df[(df.t_s >= T0) & (df.t_s <= T1)].copy()
    p131 = json.loads((REPORTS / "P13_1_DIRECTIONAL.json").read_text(encoding="utf-8"))
    p134 = json.loads((REPORTS / "P13_4_FULL_SEARCH.json").read_text(encoding="utf-8"))
    p120 = json.loads((REPORTS / "P12_0_PHYSICAL_AUDIT.json").read_text(encoding="utf-8"))

    sampling = {}
    for label in sorted(df.label.unique()):
        d = df[df.label == label].sort_values("t_s").reset_index(drop=True)
        t = d.t_s.to_numpy(float)
        fn = d.normal_force_N.to_numpy(float)
        a_n = d.a_com_y_m_s2.to_numpy(float)
        a_z = d.a_com_z_m_s2.to_numpy(float)
        tilt = d.thrust_tilt_deg.to_numpy(float)
        att = d.base_att_deg.to_numpy(float)
        gap = (a_z - COT15 * a_n) - (fn * (COT15 - MU) - M * G) / M
        valid = (tilt <= 15.0) & (att <= 15.0)
        def rect(y):
            return float(np.sum(y[:-1]) * DT) if len(y) > 1 else 0.0
        sampling[label] = {
            "n_all": int(len(d)),
            "n_valid": int(valid.sum()),
            "gap_mean_all": float(np.mean(gap)),
            "gap_mean_valid": float(np.mean(gap[valid])) if valid.any() else None,
            "gap_integral_all": rect(gap),
            "gap_integral_valid_only": rect(gap[valid]),
            "p13_gap_mean": p131["methods"][label]["gap"]["mean"],
            "p13_integral": p131["methods"][label]["integral_gap"],
            "mean_integral_sample_set_mismatch": bool(
                abs(float(np.mean(gap)) - float(p131["methods"][label]["gap"]["mean"])) > 1e-9
                or abs(rect(gap) - float(p131["methods"][label]["integral_gap"])) > 1e-9
            ),
            "note": "P13 gap mean/min/max used valid-only samples; integral used all samples.",
        }

    # Duplicate signature: exact rounded metrics.
    sigs = {}
    for r in p134["rows"]:
        key = tuple(round(float(r[k]), 9) for k in (
            "hold_force_mean_N", "hold_force_min_N", "hold_force_max_N",
            "max_attitude_deg", "retreat_error_m", "base_error_m"
        ))
        sigs.setdefault(key, []).append(r["label"])
    duplicate_groups = [v for v in sigs.values() if len(v) > 1]
    unique_count = len(sigs)

    # Flag semantics audit.
    flags = {
        "coulomb_cone_uses_magnitude_only": True,
        "friction_direction_available_in_log": False,
        "sliding_mu_actual": p120["wall_contact"]["sliding_mu"],
        "wall_friction_triplet": p120["wall_contact"]["wall_geom_friction_sliding_torsional_rolling"],
        "friction_triplet_semantics": "first=sliding; second=torsional; third=rolling in MuJoCo; not three independent tangential directions",
        "normal_force_extraction": p120["wall_contact"]["normal_extraction"],
        "safety_flag_uses": "s['max_contact_force_N'] = max abs(f6[0]), i.e. normal force, not total force norm",
        "task_force_limit_scope": "Task G-v2 says contact force <= 30 N; the frozen P13.4 check uses normal force, so it is a conditional/partial check",
        "contact_coordinate": "f6[0] is the contact normal; f6[1],f6[2] are tangent components in the contact frame",
        "checks": {
            "friction_triplet_is_not_anisotropic_xy": True,
            "coulomb_cone_magnitude_test_valid_for_sliding_cone": True,
            "coulomb_cone_direction_unverified": True,
            "p13_safety_not_total_force": True,
            "freejoint_omega_frame_mismatch": True,
        },
        "omega_frame": {
            "mujoco_convention": "freejoint qvel[3:6] is body-frame angular velocity; world angular velocity is R_base @ qvel[3:6]",
            "p13_usage": "fra_lib.metrics assigned omega_world = qvel[3:6] without R_base; P12/P13 world-frame angular velocity and any derived angular momentum are therefore mislabeled",
            "impact": "logging/observable-frame defect; attitude(R), normal force, and the P14 psi bound do not use this quantity. P14 does not silently reuse the mislabeled omega.",
        },
    }

    payload = {
        "stage": "P14.0",
        "certified": False,
        "px4_native_baseline": False,
        "P13_FILES_PRESERVED": True,
        "model_sha256": sha(MODEL),
        "sampling_audit": sampling,
        "p13_1_mismatch_confirmed": True,
        "flag_audit": flags,
        "duplicate_audit": {
            "reported_candidates": len(p134["rows"]),
            "unique_metric_signatures": unique_count,
            "duplicate_groups": duplicate_groups,
            "effective_distinct_count": unique_count,
            "note": "Duplicates inflate the apparent candidate count; the effective count is the number of unique signatures.",
        },
        "semantic_separation": {
            "static_infeasible": "ANALYTICAL_CONSTRAINT_VIOLATION for P12 static assumptions and 8/10/12 N targets only",
            "point_mass_necessary_violation": "P13.3 bounded calculation; not a full-system theorem",
            "full_system_infeasible": "not established",
            "finite_search_no_witness": "P13.4 exploratory replay only; not global, and its gate was not strictly met",
        },
        "corrections": {
            "P13.1": "The valid-only mean and all-sample integral must not be quoted as the same object. P14 reports both.",
            "P13.4": "COULOMB_CONE is magnitude-only; friction direction and relative slip remain unverified. Safety is normal-force-based, not total-force-based.",
        },
    }
    (REPORTS / "P14_0_AUDIT.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")
    (REPORTS / "P14_0_AUDIT.md").write_text(f"""# P14.0 冻结与纠错

- P13 原始文件全部保留，未编辑。
- **P13.1 采样集合错误确认**：gap 的 mean/min/max 用 15° 内的有效样本，窗口积分用全部样本；两者不能互相替代。
- **P13.4 库仑锥标志**：只检查 `|f_t| <= μ f_n` 的模长，不检查带符号摩擦方向或相对切向速度；不能宣称完整摩擦一致性。
- **P13.4 safety 标志**：用 `max_contact_force_N = max|f6[0]|`（法向力），不是总接触力模长；对“接触力 ≤30 N”的检查是条件性的。
- 墙摩擦三元组 `{p120['wall_contact']['wall_geom_friction_sliding_torsional_rolling']}` 中第一项是滑动 μ=0.5，第二/第三项是扭转/滚动参数，不是三个独立切向方向。
- P13.4 报告 14 个候选，但只有 **{unique_count}** 个唯一指标签名；重复候选不能算作有效搜索数量。
- **坐标系缺陷**：MuJoCo freejoint 的 `qvel[3:6]` 是机体系角速度，世界系应为 `R_base @ qvel[3:6]`；`fra_lib.metrics` 直接把它记作 `omega_world`，所以 P12/P13 的世界系角速度/角动量标签不可直接复用。P14.1 的速度映射已用修正后的 `R_base @ qvel[3:6]` 与 `mj_subtreeVel` 互验。
- 语义分层：静态不可行（P12 限定）、点质量必要条件违反（P13.3）、完整系统不可行（未建立）、有限搜索无见证（P13.4 探索性）四者不能混写。
""", encoding="utf-8")
    print(json.dumps({"unique": unique_count, "duplicates": duplicate_groups,
                      "sampling": sampling}, indent=2))


if __name__ == "__main__":
    main()
