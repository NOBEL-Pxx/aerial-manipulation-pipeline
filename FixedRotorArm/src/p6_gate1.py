"""P6 Gate 1: physical-model credibility checks.

No controller is added here.  Each check interrogates the existing MuJoCo
model: rotor channel wrench, forward/inverse consistency, timestep
convergence, joint reaction, and contact-parameter sensitivity.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parents[1]
XML_PATH = HERE / "models" / "fra_model.xml"
OUT = HERE / "reports"

XML_TEXT = XML_PATH.read_text(encoding="utf-8")
BASE_MASS = 1.60
ARM_MASS = 0.30 + 0.25
TOTAL_MASS = BASE_MASS + ARM_MASS
ROTOR_POS = np.array([
    [0.28, 0.22, 0.08],
    [-0.28, 0.22, 0.08],
    [-0.28, -0.22, 0.08],
    [0.28, -0.22, 0.08],
])
ROTOR_SPIN = np.array([1.0, -1.0, 1.0, -1.0])
DRAG_K = 0.018


def load_model(xml: str | None = None) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(XML_TEXT if xml is None else xml)


def initial_data(model: mujoco.MjModel) -> mujoco.MjData:
    d = mujoco.MjData(model)
    d.qpos[:] = 0.0
    d.qpos[1] = -0.15
    d.qpos[2] = 1.60
    d.qpos[3] = 1.0
    mujoco.mj_forward(model, d)
    return d


def model_sha256() -> str:
    return hashlib.sha256(XML_TEXT.encode("utf-8")).hexdigest()


def rotor_channel_test() -> dict:
    model = load_model()
    base_id = model.body("base").id
    rows = []
    base_qacc = None
    for i in range(4):
        d = initial_data(model)
        d.qvel[:] = 0.0
        d.qfrc_applied[:] = 0.0
        d.xfrc_applied[:] = 0.0
        mujoco.mj_forward(model, d)
        base_qacc = np.asarray(d.qacc[:6], float).copy()

        thrust = 5.0
        f_world = np.array([0.0, 0.0, thrust])
        m_world = np.cross(ROTOR_POS[i], f_world)
        m_world[2] += DRAG_K * ROTOR_SPIN[i] * thrust
        d.xfrc_applied[base_id, :3] = f_world
        d.xfrc_applied[base_id, 3:] = m_world
        mujoco.mj_forward(model, d)
        delta = np.asarray(d.qacc[:6], float) - base_qacc
        rows.append({
            "rotor": i,
            "thrust_N": thrust,
            "force_world_N": f_world.tolist(),
            "torque_body_Nm": m_world.tolist(),
            "linear_accel_world": delta[:3].tolist(),
            "angular_accel_world": delta[3:].tolist(),
            "expected_linear_z_m_s2": thrust / TOTAL_MASS,
            "linear_z_error_m_s2": float(delta[2] - thrust / TOTAL_MASS),
            "lateral_linear_norm_m_s2": float(np.linalg.norm(delta[:2])),
        })
    return {
        "thrust_N": 5.0,
        "total_mass_kg": TOTAL_MASS,
        "rows": rows,
        "all_positive_vertical_accel": bool(all(r["linear_accel_world"][2] > 0 for r in rows)),
        "all_torque_signs_match": bool(all(
            np.sign(r["torque_body_Nm"][0]) == np.sign(r["angular_accel_world"][0])
            and np.sign(r["torque_body_Nm"][1]) == np.sign(r["angular_accel_world"][1])
            and np.sign(r["torque_body_Nm"][2]) == np.sign(r["angular_accel_world"][2])
            for r in rows
        )),
        "max_lateral_uncommanded_accel_m_s2": float(max(r["lateral_linear_norm_m_s2"] for r in rows)),
        "max_vertical_error_m_s2": float(max(abs(r["linear_z_error_m_s2"]) for r in rows)),
    }


def forward_inverse_test(n: int = 60, seed: int = 11) -> dict:
    model = load_model()
    rng = np.random.default_rng(seed)
    residuals = []
    scales = []
    for _ in range(n):
        d = mujoco.MjData(model)
        d.qpos[:] = 0.0
        d.qpos[1] = -0.40
        d.qpos[2] = 1.70
        d.qpos[3] = 1.0
        d.qpos[7:10] = rng.uniform(-0.35, 0.35, 3)
        d.qvel[:] = rng.normal(0.0, 0.08, model.nv)
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[:6] = rng.normal(0.0, 0.5, 6)
        d.qfrc_applied[6:9] = rng.normal(0.0, 0.5, 3)
        mujoco.mj_forward(model, d)
        qacc = np.asarray(d.qacc, float).copy()
        applied = np.asarray(d.qfrc_applied, float).copy()
        mujoco.mj_inverse(model, d)
        inv = np.asarray(d.qfrc_inverse, float).copy()
        residual = inv - applied
        residuals.append(float(np.linalg.norm(residual)))
        scales.append(float(max(1.0, np.linalg.norm(applied))))
    rel = [r / s for r, s in zip(residuals, scales)]
    return {
        "samples": n,
        "max_abs_residual_N": float(max(residuals)),
        "max_relative_residual": float(max(rel)),
        "median_relative_residual": float(np.median(rel)),
        "pass": bool(max(rel) < 1e-8),
    }


def timestep_test(duration: float = 0.5) -> dict:
    dts = [0.005, 0.0025, 0.00125, 0.000625, 0.0003125]
    states = []
    for dt in dts:
        model = load_model()
        model.opt.timestep = dt
        d = mujoco.MjData(model)
        d.qpos[:] = 0.0
        d.qpos[1] = -0.40
        d.qpos[2] = 2.00
        d.qpos[3] = 1.0
        d.qvel[3:6] = np.array([0.20, -0.10, 0.15])
        n = int(round(duration / dt))
        for _ in range(n):
            mujoco.mj_step(model, d)
        state = np.asarray(d.qpos[:7], float).copy()
        states.append({
            "dt": dt,
            "steps": n,
            "z_m": float(state[2]),
            "quat": state[3:7].tolist(),
            "state": state,
        })
    ref = states[-1]["state"]
    for s in states:
        s["z_error_m"] = float(abs(s["z_m"] - ref[2]))
        s["orientation_error_rad"] = float(
            2.0 * math.acos(min(1.0, abs(float(np.dot(np.asarray(s["quat"]), ref[3:7])))))
        )
        s.pop("state", None)
    errors = [s["z_error_m"] for s in states]
    ratios = []
    for i in range(1, len(states) - 1):
        if errors[i + 1] > 1e-14:
            ratios.append(errors[i] / errors[i + 1])
    # the coarsest timestep must be usable and the sequence must converge monotonically
    pass_flag = bool(
        errors[0] < 0.02
        and errors[1] < 0.01
        and errors[-2] < 0.002
        and all(errors[i] >= errors[i + 1] - 1e-12 for i in range(len(errors) - 1))
    )
    return {"duration_s": duration, "states": states, "z_error_ratios": ratios, "pass": pass_flag}


def joint_reaction_test() -> dict:
    model = load_model()
    rows = []
    for sign in (1.0, -1.0):
        d = mujoco.MjData(model)
        d.qpos[:] = 0.0
        d.qpos[1] = -0.40
        d.qpos[2] = 1.70
        d.qpos[3] = 1.0
        d.qpos[7:10] = np.array([0.0, 0.30, 0.40])
        d.qvel[:] = 0.0
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[7] = sign * 1.0  # j1
        mujoco.mj_forward(model, d)
        rows.append({
            "torque_sign": sign,
            "base_angular_accel": np.asarray(d.qacc[3:6], float).tolist(),
            "base_linear_accel": np.asarray(d.qacc[:3], float).tolist(),
            "joint_accel": float(d.qacc[7]),
        })
    a = np.asarray(rows[0]["base_angular_accel"], float)
    b = np.asarray(rows[1]["base_angular_accel"], float)
    same_magnitude = float(np.linalg.norm(a + b) / max(1e-12, np.linalg.norm(a - b)))
    return {
        "rows": rows,
        "opposite_base_rotation": bool(np.dot(a, b) < 0.0),
        "reaction_symmetry_relative": float(same_magnitude),
        "pass": bool(np.dot(a, b) < 0.0 and same_magnitude < 1e-8),
    }


def contact_model(solref: str, solimp: str, friction: str) -> mujoco.MjModel:
    replacement = (
        f'<geom name="wall_geom" type="box" size="0.18 0.025 0.22" '
        f'solref="{solref}" solimp="{solimp}" friction="{friction}" '
        f'contype="2" conaffinity="1" rgba="0.7 0.7 0.7 0.5"/>'
    )
    xml = re.sub(r'<geom name="wall_geom"[^>]*/>', replacement, XML_TEXT)
    return mujoco.MjModel.from_xml_string(xml)


def contact_sensitivity_test() -> dict:
    variants = [
        ("soft", "0.04 1.0", "0.8 0.90 0.010", "0.5 0.1 0.1"),
        ("nominal", "0.02 1.0", "0.9 0.95 0.001", "0.5 0.1 0.1"),
        ("stiff", "0.005 1.0", "0.98 0.999 0.0001", "0.5 0.1 0.1"),
        ("low_friction", "0.02 1.0", "0.9 0.95 0.001", "0.2 0.05 0.01"),
    ]
    rows = []
    for name, solref, solimp, friction in variants:
        model = contact_model(solref, solimp, friction)
        d = mujoco.MjData(model)
        d.qpos[:] = 0.0
        d.qpos[1] = 0.0055
        d.qpos[2] = 1.60
        d.qpos[3] = 1.0
        d.qpos[7:10] = np.array([0.0, 0.0, 0.0])  # arm extends along +y
        d.qvel[:] = 0.0
        mujoco.mj_forward(model, d)
        initial_force = 0.0
        min_dist = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            geom_names = {model.geom(int(c.geom1)).name, model.geom(int(c.geom2)).name}
            if "wall_geom" in geom_names:
                force = np.zeros(6)
                mujoco.mj_contactForce(model, d, i, force)
                initial_force = max(initial_force, float(np.linalg.norm(force[:3])))
                min_dist = min(min_dist, float(c.dist))
        peak = initial_force
        for _ in range(40):
            mujoco.mj_step(model, d)
            for i in range(d.ncon):
                c = d.contact[i]
                geom_names = {model.geom(int(c.geom1)).name, model.geom(int(c.geom2)).name}
                if "wall_geom" in geom_names:
                    force = np.zeros(6)
                    mujoco.mj_contactForce(model, d, i, force)
                    peak = max(peak, float(np.linalg.norm(force[:3])))
                    min_dist = min(min_dist, float(c.dist))
        rows.append({
            "variant": name,
            "solref": solref,
            "solimp": solimp,
            "friction": friction,
            "peak_contact_force_N": float(peak),
            "min_contact_dist_m": float(min_dist),
            "finite": bool(np.isfinite(peak)),
        })
    forces = [r["peak_contact_force_N"] for r in rows]
    span = max(forces) - min(forces)
    return {
        "rows": rows,
        "force_span_N": float(span),
        "force_ratio_max_min": float(max(forces) / max(1e-9, min(forces))),
        "pass": bool(all(r["finite"] for r in rows) and span > 0.0),
    }


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    gate = {
        "gate": "G1_PHYSICAL_MODEL_CREDIBILITY",
        "model_sha256": model_sha256(),
        "checks": {
            "rotor_single_channel": rotor_channel_test(),
            "forward_inverse": forward_inverse_test(),
            "timestep_convergence": timestep_test(),
            "joint_reaction": joint_reaction_test(),
            "contact_sensitivity": contact_sensitivity_test(),
        },
    }
    checks = gate["checks"]
    gate["pass"] = bool(
        checks["rotor_single_channel"]["all_positive_vertical_accel"]
        and checks["rotor_single_channel"]["all_torque_signs_match"]
        and checks["forward_inverse"]["pass"]
        and checks["timestep_convergence"]["pass"]
        and checks["joint_reaction"]["pass"]
        and checks["contact_sensitivity"]["pass"]
    )
    path = OUT / "P6_GATE1_PHYSICS.json"
    path.write_text(json.dumps(gate, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({"path": str(path), "pass": gate["pass"]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
