"""Measure a one-step impulse balance and remove the gripper drive in a matched replay."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from compare_first_touch_bases import trial
from first_touch_v18 import contact_views, manifold
from probe_first_touch_pulses import friction_samples
from replay_contact_event_window import SETTINGS, restart


def state(v):
    data = v.robot.data
    return dict(root=data.root_com_state_w.torch[0].tolist(),
                object=v.payload.data.root_com_state_w.torch[0].tolist(),
                finger_com=data.body_com_pos_w.torch[0, [v.MOVING_BODY, v.FIXED_BODY]].tolist(),
                q=data.joint_pos.torch[0].tolist(), qd=data.joint_vel.torch[0].tolist())


def model(v):
    data = v.robot.data
    return dict(mass=data.mass_matrix.torch[0].tolist(),
                object_mass=float(v.payload.root_view.get_masses().numpy().reshape(-1)[0]),
                object_inertia=v.payload.root_view.get_inertias().numpy().reshape(3, 3).tolist(),
                jacobian=data.body_com_jacobian_w.torch[0, [0, v.MOVING_BODY, v.FIXED_BODY]].tolist(),
                gravity_compensation=data.gravity_compensation_forces.torch[0].tolist(),
                stiffness=data.joint_stiffness.torch[0].tolist(),
                damping=data.joint_damping.torch[0].tolist(),
                effort_limit=data.joint_effort_limits.torch[0].tolist(),
                ids=list(v.ids), joints=list(v.robot.joint_names))


def actuation(v):
    data = v.robot.data
    backend = v.robot.root_view
    order = data.joint_ordering.user_to_backend.numpy() if data.has_joint_ordering else np.arange(len(v.ids))
    signs = data._joint_dof_signs.numpy().reshape(-1) if data._has_reversed_joints else np.ones(len(order))
    return dict(explicit=(backend.get_dof_actuation_forces().numpy()[0, order]*signs).tolist(),
                projected=(backend.get_dof_projected_joint_forces().numpy()[0, order]*signs).tolist(),
                estimated=data.applied_torque.torch[0].tolist())


def step(v, capture, setting, dose, frame, drive_off):
    from isaaclab_physx.physics import PhysxManager

    restart(v, SETTINGS[setting])
    v.flight.yaw_des = float(Rotation.from_quat(capture["before"]["root"][3:7]).as_euler("xyz")[2])
    v.flight.yaw_init_done = True
    v.flight.yaw_rate_cmd = v.flight.yaw_rate_des = 0.
    views = contact_views(v)
    support = PhysxManager.get_physics_sim_view().create_rigid_contact_view(
        "/World/envs/env_0/Payload", filter_patterns=["/World/GraspPost"], max_contact_data_count=64)
    sensors = dict(**views, support=support)
    grip = v.ids[5]
    record = {}
    axis = None
    gains_changed = False

    def observe_input(scene, k):
        nonlocal gains_changed
        if k != frame:
            return
        record.update(pre=state(scene), model=model(scene), target=scene.sink.last.tolist())
        force, torque, world = scene.robot.permanent_wrench_composer.get_forces_and_torques()
        rotation = np.eye(3) if world else scene.rotation(np.asarray(record["pre"]["root"][3:7]))
        record["base_wrench_world"] = np.r_[rotation@force.numpy()[0, 0],
                                            rotation@torque.numpy()[0, 0]].tolist()
        record["payload_force_world"] = (dose*axis).tolist()
        if drive_off:
            scene.robot.write_joint_stiffness_to_sim_index(stiffness=0., joint_ids=[grip])
            gains_changed = True
            scene.robot.write_joint_damping_to_sim_index(damping=0., joint_ids=[grip])

    def observe(scene, k, contact):
        nonlocal axis
        if k == 0:
            axis = scene.tool_pose()["rf"][:, 0].copy()
            axis[2] = 0.
            axis /= np.linalg.norm(axis)
        if k != frame:
            return
        record["post"] = state(scene)
        obj = np.asarray(record["post"]["object"])
        record["normal"] = dict(**contact, support=manifold(support, scene.DT, obj, np.zeros(13)))
        record["friction"] = {name: friction_samples(view, scene.DT) for name, view in sensors.items()}
        record["actuation"] = actuation(scene)
        record["force_N"] = scene.contact_forces()

    try:
        result = trial(v, capture, "underactuated", dose, views, observe=observe,
                       observe_input=observe_input, frames=frame)
    finally:
        if gains_changed:
            v.robot.write_joint_stiffness_to_sim_index(
                stiffness=record["model"]["stiffness"][grip], joint_ids=[grip])
            v.robot.write_joint_damping_to_sim_index(
                damping=record["model"]["damping"][grip], joint_ids=[grip])
    if not result["match"]["valid"] or result["aborted"] or "post" not in record:
        raise RuntimeError(f"Unmatched replay: {setting}, {dose}, {frame}, {drive_off}")
    return record


def run(source, out, setting):
    source = source.resolve()
    out = out.resolve()
    scores_file = source/"scores.json"
    scores = json.loads(scores_file.read_bytes())
    manifest = json.loads((source/"replays"/setting/"manifest.json").read_bytes())
    critical = {(r["group"], r["load_N"]) for r in scores["critical"] if r["load_N"] < 0}
    out.mkdir(parents=True, exist_ok=False)
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "recontact_impulse", "--headless"]
    import auto_skill_v18 as v

    try:
        v.STUB.yaw_follow = False
        for row in scores["episodes"]:
            group, dose = row["group"], row["load_N"]
            if (group, dose) not in critical:
                continue
            raw = (source/group/"summary.json").read_bytes()
            if hashlib.sha256(raw).hexdigest() != manifest["accepted_approach_sha256"][group]:
                raise RuntimeError(f"Snapshot changed: {group}")
            capture = json.loads(raw)["first_touch_capture"]
            anchors = dict(establish=row["actual"]["capture"]["solver_frames"][setting]-2,
                           sustained=row["forecasts"]["candidate"]["clocks"]["recontact"]+1)
            for anchor, frame in anchors.items():
                nominal = step(v, capture, setting, dose, frame, False)
                if not np.allclose(nominal["force_N"], row["physx_N"][setting][frame-1], atol=1e-5, rtol=0.):
                    raise RuntimeError(f"Nominal replay changed: {group}/{setting}/{frame}")
                off = step(v, capture, setting, dose, frame, True)
                for key in nominal["pre"]:
                    if not np.allclose(nominal["pre"][key], off["pre"][key], atol=1e-7, rtol=0.):
                        raise RuntimeError(f"Drive intervention changed pre-state {key}: {group}/{setting}/{frame}")
                path = out/f"{group}_{anchor}.json"
                path.write_text(json.dumps(dict(group=group, setting=setting, load_N=dose, anchor=anchor,
                                                frame=frame, dt=v.DT, nominal=nominal, drive_off=off),
                                           separators=(",", ":")), encoding="utf-8")
                print(group, setting, anchor, frame, nominal["force_N"], off["force_N"], flush=True)
        (out/"manifest.json").write_text(json.dumps(dict(setting=setting,
            scores_sha256=hashlib.sha256(scores_file.read_bytes()).hexdigest(),
            collector_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()), indent=2), encoding="utf-8")
    finally:
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("setting", choices=SETTINGS)
    args = parser.parse_args()
    run(args.source, args.out, args.setting)
