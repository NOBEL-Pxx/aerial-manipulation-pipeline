"""P7.4: boundary-case feasibility evidence, small witness search, independent replay.

No full-scale oracle. States are deliberately conservative.
"""
from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

import fra_lib as fl
import p7_core as pc

OUT = Path(__file__).resolve().parents[1] / "reports"


def replay_commands(case: dict, log: list[dict]) -> dict:
    model = pc.load_no_wall_model()
    model.opt.timestep = fl.DT
    scale = case["arm_mass_kg"] / 0.55
    for body_name in ("arm_base", "l2"):
        bid = model.body(body_name).id
        model.body_mass[bid] *= scale
        model.body_inertia[bid] *= scale
    d = fl.initial_data(model)
    max_diff = 0.0
    base_positions = []
    for row in log:
        p_before = np.asarray(d.qpos[:3], float).copy()
        base_positions.append(p_before.tolist())
        max_diff = max(max_diff, float(np.linalg.norm(p_before - np.asarray(row["base_p"], float))))
        R = fl.R_of(d)
        thrust = np.asarray(row["thrust_actual"], float)
        f_body = np.array([0.0, 0.0, float(np.sum(thrust))])
        m_body = np.zeros(3)
        for i in range(4):
            fi = np.array([0.0, 0.0, float(thrust[i])])
            m_body += np.cross(fl.ROTOR_POS[i], fi)
            m_body[2] += fl.DRAG_K * fl.ROTOR_SPIN[i] * float(thrust[i])
        base_id = model.body("base").id
        d.xfrc_applied[:] = 0.0
        d.xfrc_applied[base_id, :3] = R @ f_body
        d.xfrc_applied[base_id, 3:] = R @ m_body
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[6:9] = np.asarray(row["tau_cmd"], float)
        mujoco.mj_step(model, d)
    p_after_last = np.asarray(d.qpos[:3], float).copy()
    return {
        "max_replay_position_difference_m": max_diff,
        "final_replay_position_m": p_after_last.tolist(),
        "final_logged_position_m": log[-1]["base_p"],
        "replay_consistent": bool(max_diff < 1e-9),
    }


def main() -> None:
    ref = json.loads((OUT / "P7_REFERENCE_REALIZABILITY.json").read_text(encoding="utf-8"))
    by_id = {c["condition_id"]: c for c in ref["conditions"]}
    p72 = json.loads((OUT / "P7_NUMERICAL_ATTRIBUTION.json").read_text(encoding="utf-8"))
    p72_case = next(c for c in p72["cases"] if c["case"]["id"] == "C_055kg_2p0Hz")
    p72_run = next(r for r in p72_case["runs"] if abs(r["dt_phys_s"] - fl.DT) < 1e-12)

    # Small witness search only on the C2 case: 8 phase offsets of the same reference.
    witness_phases = [float(x) for x in np.linspace(0.0, 2.0 * np.pi, 8, endpoint=False)]
    witness_runs = []
    for ph in witness_phases:
        r = pc.simulate("A", "fast_arm", duration=3.0, arm_mass_kg=0.55,
                        joint_freq_hz=2.0, phase=ph, collect_log=True)
        r.pop("_log", None)
        witness_runs.append({"phase_rad": ph, "task_success": r["task_success"],
                             "task_error": r["task_error"],
                             "max_base_error_m": r["max_base_pos_error_m"],
                             "max_attitude_deg": r["max_base_attitude_deg"]})
    witness_success = any(w["task_success"] for w in witness_runs)

    # Independent open-loop replay of the C2/A command history at the nominal step.
    c2 = by_id["C2_055kg_2p0Hz"]
    replay_case = {"arm_mass_kg": 0.55}
    replay_log = pc.simulate("A", "fast_arm", duration=3.0, arm_mass_kg=0.55,
                              joint_freq_hz=2.0, phase=0.0, collect_log=True)["_log"]
    replay = replay_commands(replay_case, replay_log)

    states = []
    for cid, c in by_id.items():
        actual_success = any(a["task_success"] for a in c["actual"])
        ref_viol = not c["necessary_conditions_ok"]
        if ref_viol:
            state = "REFERENCE_CONSTRAINT_VIOLATION"
        elif actual_success:
            state = "FEASIBLE_WITNESS_FOUND"
        elif cid == "C2_055kg_2p0Hz":
            state = "FEASIBLE_WITNESS_FOUND" if witness_success else "NO_WITNESS_FOUND"
        else:
            state = "NO_WITNESS_FOUND"
        states.append({
            "condition_id": cid, "state": state,
            "basis": {
                "reference_necessary_violation": ref_viol,
                "reference_violation_reasons": c["reference_violation_reasons"],
                "actual_task_success_any_mode": actual_success,
                "all_actual_task_success": [a["mode"] for a in c["actual"] if a["task_success"]],
                "inverse": c["inverse"],
                "alloc_residual_max": c["inverse"]["max_alloc_residual_N_or_Nm"],
                "horizontal_force_max_N": c["inverse"]["max_horizontal_force_norm_N"],
            },
        })

    event_chain = p72_run["event_chain"]
    out = {
        "stage": "P7.4_feasibility_evidence",
        "contract": [
            "Not a full-scale oracle; no online performance claim.",
            "REFERENCE_CONSTRAINT_VIOLATION means only this reference violates a necessary limit; it does not prove other trajectories are infeasible.",
            "NO_WITNESS_FOUND is an evidence state, not PROVEN_INFEASIBLE_UNDER_ASSUMPTIONS.",
            "FEASIBLE_WITNESS_FOUND for C1 is an empirical controller witness, not a mathematical proof.",
            "MuJoCo prototype only; not PX4 native; certified=false.",
        ],
        "conditions": states,
        "witness_search": {
            "condition_id": "C2_055kg_2p0Hz", "phase_offsets_rad": witness_phases,
            "runs": witness_runs, "success": witness_success,
            "scope": "8 phase offsets, same amplitude/frequency, same controller; not an optimizer.",
        },
        "replay": {"condition_id": "C2_055kg_2p0Hz", "mode": "A", **replay},
        "event_chain_C2_A": {
            "source": "P7.2 nominal dt 0.0025 s",
            "first_events": p72_run["first_events_s"],
            "chain": event_chain,
            "interpretation": "Joint torque saturation starts at t=0 from the initial reference mismatch; attitude/tilt and speed events precede the metre-level drift. This is an event chain, not merely a final displacement.",
        },
        "motor_dynamic_check": {
            "rotor_state_update_period_s": fl.DT,
            "integrator": "implicitfast",
            "note": "Rotor state is updated once per 2.5 ms control period; physics substeps do not change the motor state rate. This was held fixed in P7.2.",
        },
        "forbidden_states": ["PROVEN_INFEASIBLE_UNDER_ASSUMPTIONS", "ORACLE_ERROR"],
        "certified": False,
        "PX4_NATIVE_BASELINE": False,
    }
    (OUT / "P7_FEASIBILITY_EVIDENCE.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print("witness", witness_success, "replay", replay)
    print("states", [(s["condition_id"], s["state"]) for s in states])
    print("written")


if __name__ == "__main__":
    main()
