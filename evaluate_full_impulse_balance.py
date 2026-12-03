"""Audit the 12-DoF impulse equation using paired PhysX step measurements."""

import argparse
import json
from pathlib import Path

import numpy as np

from contact_friction_drive import build, predict
from contact_local_dynamics import skew
from evaluate_contact_impulse_step import score_predictions


CASES = ("null_a", "null_b", "roll_pos", "roll_neg", "lateral_pos", "lateral_neg")


def rotation(quat):
    q = np.asarray(quat, dtype=float)
    q /= np.linalg.norm(q)
    cross = skew(q[:3])
    return np.eye(3) + 2*q[3]*cross + 2*cross@cross


def capture_impulses(case, generalized):
    dt = case["dt"]
    row = case["readings"][1]
    n = len(generalized["robot_mass"])
    accum = {name: np.zeros(n) for name in ("normal", "friction")}
    obj = {name: np.zeros(6) for name in ("normal", "friction", "support_normal", "support_friction")}
    jac = np.asarray(generalized["finger_jacobians"])
    fcom = np.asarray(generalized["finger_com"])
    ocom = np.asarray(generalized["object_com"])
    robot_contact = case["trial"]["rows"][0]["manifold"]
    for index, label in enumerate(("moving", "fixed")):
        normal = [(r["point_m"], dt*r["normal_force_N"]*np.asarray(r["normal_w"]))
                  for r in robot_contact[label]]
        tangent = [(r["point_m"], np.asarray(r["impulse_Ns"])) for r in row["friction"][label]]
        for name, contacts in (("normal", normal), ("friction", tangent)):
            for point, force in contacts:
                point = np.asarray(point)
                j = jac[index, :3] - skew(point-fcom[index])@jac[index, 3:]
                accum[name] += j.T@force
                obj[name] -= np.r_[force, np.cross(point-ocom, force)]
    for r in row["support_contacts"]:
        force = dt*r["normal_force_N"]*np.asarray(r["normal_w"])
        obj["support_normal"] += np.r_[force, np.cross(np.asarray(r["point_m"])-ocom, force)]
    for r in row["friction"]["support"]:
        force = np.asarray(r["impulse_Ns"])
        obj["support_friction"] += np.r_[force, np.cross(np.asarray(r["point_m"])-ocom, force)]
    return accum, obj


def step_data(case, generalized):
    step = case["readings"][1]["full_balance"]
    root, obj = np.asarray(step["root_com"]), np.asarray(step["payload_com"])
    joints = np.asarray(step["joint_velocity_rad_s"])
    q = np.asarray(step["joint_position_rad"])
    target = q.copy()
    target[step["target_indices"]] = step["joint_target_rad"]
    k, d, limit = (np.asarray(step[field]) for field in
                  ("stiffness_Nm_rad", "damping_Nms_rad", "effort_limit_Nm"))
    implicit = np.clip(k*(target-q)-d*joints, -limit, limit)
    command = next(row for row in case["input_wrenches"] if row["frame"] == 1)
    r = np.eye(3) if command["is_global"] else rotation(command["base_quat_xyzw"])
    ext = case["dt"]*np.r_[r@command["force_N"], r@command["torque_Nm"], np.zeros(len(joints))]
    robot_contact, object_contact = capture_impulses(case, generalized)
    return dict(velocity=np.r_[root[7:], joints], object_velocity=obj[7:], input=ext,
                implicit=implicit, projected=np.asarray(step["projected_joint_force_Nm"]),
                explicit=np.asarray(step["explicit_effort_Nm"]), target=target,
                estimated=np.asarray(step["estimated_applied_torque_Nm"]),
                robot_contact=robot_contact, object_contact=object_contact)


def run(folder, original):
    trials = {name: json.loads((folder/name/"pulse.json").read_bytes()) for name in CASES}
    for name, trial in trials.items():
        prior = json.loads((original/name/"pulse.json").read_bytes())
        for a, b in zip(trial["readings"], prior["readings"], strict=True):
            if a["probes"] != b["probes"] or a["force_N"] != b["force_N"]:
                raise ValueError(f"Read-only instrumentation changed the replay in {name}")
    calibration = trials["null_a"]
    g = calibration["impulse_system"]["generalized"]
    mass = np.asarray(g["robot_mass"])
    object_mass = np.linalg.inv(np.asarray(g["object_mobility"]))
    dt = calibration["dt"]
    data = {name: step_data(trial, g) for name, trial in trials.items()}
    baseline = data["null_a"]
    grip = 6 + calibration["readings"][1]["drive"]["joint_index"]
    inverse = np.linalg.inv(mass)
    fixed_robot = np.asarray(g["robot_rows"][1])@inverse
    fixed_object = np.asarray(g["object_rows"][1])@np.asarray(g["object_mobility"])
    balances = {}
    for name, state in data.items():
        dv = state["velocity"] - baseline["velocity"]
        momentum = mass@dv
        parts = {"base_wrench": state["input"]-baseline["input"]}
        for kind in ("normal", "friction"):
            parts[kind] = state["robot_contact"][kind]-baseline["robot_contact"][kind]
        for kind in ("implicit", "projected", "explicit", "estimated"):
            parts[kind] = dt*np.r_[np.zeros(6), state[kind]-baseline[kind]]
        known = sum(parts[kind] for kind in ("base_wrench", "normal", "friction", "explicit"))
        residual = momentum-known-parts["implicit"]
        projected_residual = momentum-known-parts["projected"]
        object_parts = {kind: value-baseline["object_contact"][kind]
                        for kind, value in state["object_contact"].items()}
        object_momentum = object_mass@(state["object_velocity"]-baseline["object_velocity"])
        object_residual = object_momentum-sum(object_parts.values())
        implicit_per_joint = inverse[grip, 6:]*parts["implicit"][6:]
        projected_per_joint = inverse[grip, 6:]*parts["projected"][6:]
        actual_input = parts["base_wrench"][:6]/dt
        expected_input = np.zeros(6)
        if name.startswith("roll"):
            expected_input[3:] = trials[name]["amplitude"]*np.asarray(trials[name]["direction"])
        elif name.startswith("lateral"):
            expected_input[:3] = trials[name]["amplitude"]*np.asarray(trials[name]["direction"])
        balances[name] = dict(
            observed_delta_velocity=dv.tolist(), momentum=momentum.tolist(),
            robot_impulses={kind: impulse.tolist() for kind, impulse in parts.items()},
            residual_using_post_state_pd=residual.tolist(),
            residual_using_projected_force=projected_residual.tolist(),
            residual_before_drive=(momentum-known).tolist(),
            object_momentum=object_momentum.tolist(),
            object_impulses={kind: impulse.tolist() for kind, impulse in object_parts.items()},
            object_residual=object_residual.tolist(),
            input_error=float(np.linalg.norm(actual_input-expected_input)),
            gripper_contribution={kind: float(inverse[grip]@impulse) for kind, impulse in parts.items()},
            gripper_pd_contribution_per_joint=implicit_per_joint.tolist(),
            gripper_projected_contribution_per_joint=projected_per_joint.tolist(),
            gripper_residual_using_pd=float(inverse[grip]@residual),
            gripper_residual_using_projected=float(inverse[grip]@projected_residual),
            fixed_gap_rate_robot_mm_s={kind: float(1000*fixed_robot@impulse)
                                       for kind, impulse in parts.items()},
            fixed_gap_rate_object_mm_s={kind: float(1000*fixed_object@impulse)
                                        for kind, impulse in object_parts.items()},
            fixed_gap_rate_balance_residual_mm_s=float(
                1000*(fixed_robot@projected_residual+fixed_object@object_residual)),
            target_difference_rad=(state["target"]-baseline["target"]).tolist(),
        )
    forecasts = {}
    for label, full in (("gripper_drive", False), ("all_joint_drives", True)):
        model = build(calibration, True, full_drive=full)
        forecasts[label] = score_predictions(calibration, folder, lambda dose: predict(model, dose))
    return dict(joint_names=calibration["readings"][1]["full_balance"]["joint_names"],
                gripper_index=grip, dt=dt, balances=balances, forecasts=forecasts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("original", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    data = run(args.folder, args.original)
    output = args.output or args.folder/"balance.json"
    with output.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2)
    for model, result in data["forecasts"].items():
        print(model, result["pass_gate"])
        for channel, detail in result["channels"].items():
            print(channel, detail["comparison"])
