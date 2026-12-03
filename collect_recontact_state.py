"""Replay archived independent approaches and measure a local state at recontact."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from compare_contact_mode_graphs import ContactState
from compare_first_touch_bases import trial
from contact_impulse_step import contact_system
from first_touch_v18 import contact_views, manifold, state
from replay_contact_event_window import SETTINGS, restart


def local_state(scene, contact, post, frame, axis):
    snapshot = state(scene)
    if not all(contact.values()) or not post:
        return dict(frame=frame, unavailable="Missing finger or support witness")
    # Choose by geometric separation. Finger contact forces remain labels.
    moving, fixed = (min(contact[name], key=lambda p: p["separation_m"])
                     for name in ("moving", "fixed"))
    post = sorted(post, key=lambda p: p["separation_m"])[:4]
    system = contact_system(scene, (moving, fixed), post)
    for witness in system["witnesses"][:2]:
        witness.pop("normal_force_N", None)
    data = scene.robot.data
    obj = scene.payload.data.root_com_state_w.torch[0]
    return dict(frame=frame, system=system, load_axis=axis.tolist(),
                support_force_N=sum(p["normal_force_N"] for p in post),
                robot_velocity=(data.root_com_state_w.torch[0, 7:].tolist()+snapshot["joint_vel"]),
                object_velocity=obj[7:].tolist(), stiffness=data.joint_stiffness.torch[0].tolist(),
                damping=data.joint_damping.torch[0].tolist(), gripper_index=int(scene.ids[5]),
                joint_pos=snapshot["joint_pos"], joint_target=snapshot["joint_target"])


def run(source, out, setting):
    scores_path = source/"scores.json"
    scores = json.loads(scores_path.read_bytes())
    manifest = json.loads((source/"replays"/setting/"manifest.json").read_bytes())
    out.mkdir(parents=True, exist_ok=False)
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "recontact_state", "--headless"]
    import auto_skill_v18 as v
    from isaaclab_physx.physics import PhysxManager

    try:
        v.STUB.yaw_follow = False
        for row in scores["episodes"]:
            group, dose = row["group"], row["load_N"]
            trigger = row["forecasts"]["candidate"]["clocks"]["recontact"]
            # With no predicted transition, the candidate force trajectory is unchanged.
            if trigger is None:
                continue
            raw = (source/group/"summary.json").read_bytes()
            if hashlib.sha256(raw).hexdigest() != manifest["accepted_approach_sha256"][group]:
                raise RuntimeError(f"Snapshot changed: {group}")
            capture = json.loads(raw)["first_touch_capture"]
            iterations = restart(v, SETTINGS[setting])
            v.flight.yaw_des = float(Rotation.from_quat(capture["before"]["root"][3:7]).as_euler("xyz")[2])
            v.flight.yaw_init_done = True
            v.flight.yaw_rate_cmd = v.flight.yaw_rate_des = 0.
            views = contact_views(v)
            support = PhysxManager.get_physics_sim_view().create_rigid_contact_view(
                "/World/envs/env_0/Payload", filter_patterns=["/World/GraspPost"],
                max_contact_data_count=64)
            data, phase = {}, ContactState()

            def observe(scene, frame, contact):
                if frame == 0:
                    axis = scene.tool_pose()["rf"][:, 0].copy()
                    axis[2] = 0.
                    data["axis"] = axis/np.linalg.norm(axis)
                    return
                before = phase.mode
                phase.update(scene.contact_forces()[1])
                oracle = before == 1 and phase.mode == 2 and "oracle" not in data
                if frame != trigger and not oracle:
                    return
                obj = scene.payload.data.root_com_state_w.torch[0].numpy()
                post = manifold(support, scene.DT, obj, np.zeros(13))
                snapshot = local_state(scene, contact, post, frame, data["axis"])
                if frame == trigger:
                    data["predicted"] = snapshot
                if oracle:
                    data["oracle"] = snapshot

            record = trial(v, capture, "underactuated", dose, views, observe=observe, frames=30)
            data.pop("axis")
            forces = [r["force_N"] for r in record["rows"]]
            path = out/f"{group}_{dose:+.3f}.json"
            path.write_text(json.dumps(dict(group=group, load_N=dose, setting=setting,
                            iterations=iterations, match=record["match"], aborted=record["aborted"],
                            trigger=trigger, snapshots=data, forces_N=forces), indent=2), encoding="utf-8")
            print(setting, group, dose, trigger, record["onset"],
                  {name: snap.get("unavailable", snap["frame"]) for name, snap in data.items()}, flush=True)
        (out/"manifest.json").write_text(json.dumps(dict(setting=setting,
            scores_sha256=hashlib.sha256(scores_path.read_bytes()).hexdigest(),
            collector_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()), indent=2), encoding="utf-8")
    finally:
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("setting", choices=SETTINGS)
    args = parser.parse_args()
    run(args.source.resolve(), args.out.resolve(), args.setting)
