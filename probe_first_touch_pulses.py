"""Isolated one-step wrench probes on the matched v18 first contact."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
import torch

from compare_first_touch_bases import trial
from contact_local_dynamics import snapshot_model
from first_touch_v18 import contact_views, manifold as read_manifold


CASES = {"null_a": (1, 0.), "null_b": (1, 0.), "roll_pos": (1, .020),
         "roll_neg": (1, -.020), "lateral_pos": (4, .150), "lateral_neg": (4, -.150)}


def friction_samples(view, dt):
    method = getattr(view, "get_friction_contact_data", None) or view.get_friction_data
    force, point, count, start = [a.numpy() for a in method(dt=1.)]
    records = []
    for n, i in zip(count.flat, start.flat, strict=True):
        for k in range(int(i), int(i+n)):
            if k >= len(force):
                raise RuntimeError("Friction buffer overflow")
            records.append(dict(point_m=point[k].tolist(), impulse_Ns=force[k].tolist(),
                                equivalent_force_N=(force[k]/dt).tolist()))
    return records


def run(out, capture, case, visible, impulse_input=False, measure_drive=False, full_balance=False,
        amplitude_scale=1., solver_iterations=None, restart_default_solver=False):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "first_touch_pulse"]
    if not visible:
        sys.argv.append("--headless")
    import auto_skill_v18 as v

    solver = None
    solver_before = None
    if solver_iterations is not None or restart_default_solver:
        from pxr import PhysxSchema, UsdPhysics

        v.sim.stop()
        scenes = [p for p in v.sim.stage.Traverse() if p.IsA(UsdPhysics.Scene)]
        if len(scenes) != 1:
            raise RuntimeError("Expected exactly one physics scene")
        api = PhysxSchema.PhysxSceneAPI.Apply(scenes[0])
        def iteration_bounds():
            return [api.GetMinPositionIterationCountAttr().Get(), api.GetMaxPositionIterationCountAttr().Get(),
                    api.GetMinVelocityIterationCountAttr().Get(), api.GetMaxVelocityIterationCountAttr().Get()]

        solver_before = iteration_bounds()
        expected = solver_before
        if solver_iterations is not None:
            position, velocity = solver_iterations
            api.CreateMinPositionIterationCountAttr(position)
            api.CreateMaxPositionIterationCountAttr(position)
            api.CreateMinVelocityIterationCountAttr(velocity)
            api.CreateMaxVelocityIterationCountAttr(velocity)
            expected = [position, position, velocity, velocity]
        v.sim.reset()
        v.scene.reset()
        solver = iteration_bounds()
        if solver != expected:
            raise RuntimeError(f"Solver iteration attributes did not match: {solver}")

    index, amplitude = CASES[case]
    amplitude *= amplitude_scale
    readings = []
    landmarks = []
    model = None
    direction = None
    panel = None
    support = None
    impulse_data = None
    support_anchors = []
    views = None
    input_wrenches = []

    def states(scene):
        data = scene.robot.data
        obj = scene.payload.data.root_com_state_w.torch[0].numpy().copy()
        return obj, [data.body_com_state_w.torch[0, body].numpy().copy()
                     for body in (scene.MOVING_BODY, scene.FIXED_BODY)]

    def world_point(scene, body, local):
        offset = scene.rotation(body[3:7]) @ local
        return body[:3] + offset, body[7:10] + np.cross(body[10:], offset)

    def observe(scene, frame, manifold):
        nonlocal model, direction, impulse_data
        obj, fingers = states(scene)
        support_contacts = (None if support is None else
                            read_manifold(support, scene.DT, obj, np.zeros(13)))
        if frame == 0:
            model = snapshot_model(scene, manifold)
            if not model["available"]:
                raise RuntimeError(f"Invalid local model: {model}")
            for witness, finger in zip(model["witnesses"], fingers, strict=True):
                p = np.asarray(witness["point_m"])
                landmarks.append((scene.rotation(finger[3:7]).T @ (p-finger[:3]),
                                  scene.rotation(obj[3:7]).T @ (p-obj[:3]),
                                  np.asarray(witness["normal_w"])))
            if index == 1:
                quat = scene.robot.data.root_com_state_w.torch[0, 3:7].numpy()
                direction = scene.rotation(quat)[:, 0].copy()
            else:
                direction = scene.tool_pose()["rf"][:, 0].copy()
                direction[2] = 0
                direction /= np.linalg.norm(direction)
            if impulse_input:
                from contact_impulse_step import contact_system

                loaded = (list(support_contacts) if solver is not None else
                          [r for r in support_contacts if r["normal_force_N"] > 0])
                if not loaded or (solver is None and len(loaded) != 4):
                    raise RuntimeError(f"Expected four loaded support witnesses, observed {len(loaded)}")
                impulse_data = contact_system(scene, model["witnesses"], loaded)
                support_anchors.extend(
                    (scene.rotation(obj[3:7]).T @ (np.asarray(r["point_m"])-obj[:3]),
                     np.asarray(r["normal_w"])) for r in loaded)
        probes = []
        for finger, (local_finger, local_obj, normal) in zip(fingers, landmarks, strict=True):
            pf, vf = world_point(scene, finger, local_finger)
            po, vo = world_point(scene, obj, local_obj)
            probes.append(dict(gap_change_m=float((pf-po) @ normal),
                               gap_rate_m_s=float((vf-vo) @ normal),
                               finger_point_m=pf.tolist(), object_point_m=po.tolist()))
        anchor, _, normal = landmarks[0]
        point, _ = world_point(scene, fingers[0], anchor)
        matched = [r for r in manifold["moving"]
                   if np.linalg.norm(np.subtract(r["point_m"], point)) <= .002
                   and np.dot(r["normal_w"], normal) >= np.cos(np.radians(15))]
        readings.append(dict(frame=frame, probes=probes, force_N=scene.contact_forces(),
                             matched_first_points=len(matched),
                             first_point_force_N=sum(r["normal_force_N"] for r in matched)))
        if support is not None:
            readings[-1]["support_contacts"] = support_contacts
        if measure_drive:
            data = scene.robot.data
            root = scene.robot.root_view
            grip = scene.ids[5]
            q = float(data.joint_pos.torch[0, grip])
            speed = float(data.joint_vel.torch[0, grip])
            target = float(scene.sink.last[5])
            stiffness = float(data.joint_stiffness.torch[0, grip])
            damping = float(data.joint_damping.torch[0, grip])
            limit = float(data.joint_effort_limits.torch[0, grip])
            backend_grip = (int(data.joint_ordering.user_to_backend.numpy()[grip])
                            if data.has_joint_ordering else grip)
            readings[-1]["drive"] = dict(
                joint_index=grip, position_rad=q, velocity_rad_s=speed, target_rad=target,
                stiffness_Nm_rad=stiffness, damping_Nms_rad=damping, effort_limit_Nm=limit,
                pd_from_post_state_Nm=float(np.clip(stiffness*(target-q)-damping*speed, -limit, limit)),
                explicit_effort_Nm=float(root.get_dof_actuation_forces().numpy()[0, backend_grip]),
                projected_joint_force_Nm=float(root.get_dof_projected_joint_forces().numpy()[0, backend_grip]),
                applied_torque_estimate_Nm=float(data.applied_torque.torch[0, grip]),
            )
            readings[-1]["friction"] = {
                key: friction_samples(view, scene.DT)
                for key, view in {**views, "support": support}.items()
            }
        if full_balance:
            data = scene.robot.data
            root = scene.robot.root_view
            order = (data.joint_ordering.user_to_backend.numpy()
                     if data.has_joint_ordering else np.arange(len(scene.robot.joint_names)))
            signs = (data._joint_dof_signs.numpy().reshape(-1)
                     if data._has_reversed_joints else np.ones(len(order)))
            readings[-1]["full_balance"] = dict(
                joint_names=list(scene.robot.joint_names),
                root_com=data.root_com_state_w.torch[0].tolist(),
                payload_com=obj.tolist(),
                joint_position_rad=data.joint_pos.torch[0].tolist(),
                joint_velocity_rad_s=data.joint_vel.torch[0].tolist(),
                joint_target_rad=scene.sink.last.tolist(),
                target_indices=scene.ids,
                stiffness_Nm_rad=data.joint_stiffness.torch[0].tolist(),
                damping_Nms_rad=data.joint_damping.torch[0].tolist(),
                effort_limit_Nm=data.joint_effort_limits.torch[0].tolist(),
                explicit_effort_Nm=(root.get_dof_actuation_forces().numpy()[0, order]*signs).tolist(),
                projected_joint_force_Nm=(root.get_dof_projected_joint_forces().numpy()[0, order]*signs).tolist(),
                estimated_applied_torque_Nm=data.applied_torque.torch[0].tolist(),
            )
        if impulse_input and frame == 1 and solver is None:
            available = list(support_contacts)
            velocity = [r["gap_rate_m_s"] for r in probes]
            force = [readings[-1]["first_point_force_N"], scene.contact_forces()[0]]
            match_errors = []
            for local, normal in support_anchors:
                p, speed = world_point(scene, obj, local)
                if not available:
                    raise RuntimeError("Support contact count changed during the calibration step")
                k = min(range(len(available)), key=lambda i:
                        np.linalg.norm(np.subtract(available[i]["point_m"], p)))
                nearest = available.pop(k)
                error = float(np.linalg.norm(np.subtract(nearest["point_m"], p)))
                if error > .002 or np.dot(nearest["normal_w"], normal) < np.cos(np.radians(15)):
                    raise RuntimeError(f"Support contact correspondence failed at {error} m")
                match_errors.append(error)
                velocity.append(float(speed @ normal))
                force.append(nearest["normal_force_N"])
            impulse_data.update(null_velocity_m_s=velocity, null_force_N=force,
                                support_match_error_m=match_errors)

    def intervene(scene, frame, env):
        if frame != 1 or amplitude == 0:
            return
        impulse = torch.tensor(direction*amplitude, dtype=torch.float32).reshape(1, 1, 3)
        zero = torch.zeros_like(impulse)
        scene.robot.permanent_wrench_composer.add_forces_and_torques_index(
            forces=impulse if index == 4 else zero,
            torques=impulse if index == 1 else zero,
            body_ids=(0,), env_ids=env, is_global=True)

    def show(frame):
        v.sim.render()
        v.app.update()

    def record_input(scene, frame):
        composer = scene.robot.permanent_wrench_composer
        force, torque, is_global = composer.get_forces_and_torques()
        input_wrenches.append(dict(frame=frame, force_N=force.numpy()[0, 0].tolist(),
                                   torque_Nm=torque.numpy()[0, 0].tolist(), is_global=is_global,
                                   base_quat_xyzw=scene.robot.data.root_quat_w.torch[0].tolist()))

    try:
        if visible or impulse_input or measure_drive:
            from isaaclab_physx.physics import PhysxManager

            support = PhysxManager.get_physics_sim_view().create_rigid_contact_view(
                "/World/envs/env_0/Payload", filter_patterns=["/World/GraspPost"],
                max_contact_data_count=64)
        if visible:
            import carb.settings
            import omni.timeline
            import omni.ui as ui
            from isaacsim.core.rendering_manager import ViewportManager

            timeline = omni.timeline.get_timeline_interface()
            timeline.set_auto_update(False)
            settings = carb.settings.get_settings()
            settings.set_bool("/app/player/playSimulations", False)
            panel = ui.Window("Matched First Touch | Pulse", width=425, height=135)
            with panel.frame, ui.VStack():
                label = ui.Label(f"{case} | one physics step")
                detail = ui.Label("Measuring both jaw contacts")
            obj = np.asarray(capture["after"]["payload"][:3])
            ViewportManager.set_camera_view("/OmniverseKit_Persp",
                eye=tuple(obj + [.58, -.68, .36]), target=tuple(obj + [-.14, 0, .15]))
        views = contact_views(v)
        row = trial(v, capture, "underactuated", 0., views,
                    show if visible else None, detailed=True,
                    intervention=intervene, observe=observe, frames=8,
                    observe_input=record_input if full_balance else None)
        result = dict(case=case, amplitude=amplitude, direction=direction.tolist(), dt=v.DT,
                      model=model, readings=readings, trial=row)
        if impulse_data is not None:
            result["impulse_system"] = impulse_data
        if full_balance:
            result["input_wrenches"] = input_wrenches
        if solver is not None:
            result["solver_min_max_position_velocity"] = solver
            result["solver_before_restart"] = solver_before
            result["solver_backend_restarted"] = True
        path = out / "pulse.json"
        path.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(case, row["match"], readings[1], flush=True)
        if panel is not None:
            v.sim.pause()
            timeline.pause()
            label.text = f"PAUSED | {case}"
            detail.text = f"First-step moving force {readings[1]['first_point_force_N']*1000:.2f} mN"
            root = v.robot.root_view.get_root_transforms().numpy().copy()
            obj = v.payload.root_view.get_transforms().numpy().copy()
            start = time.monotonic()
            while v.app.is_running() and time.monotonic()-start < 180:
                if timeline.is_playing():
                    timeline.pause()
                v.app.update()
                if "inspection" not in result and time.monotonic()-start >= 5:
                    result["inspection"] = dict(
                        paused=not timeline.is_playing(),
                        root_drift_m=float(np.linalg.norm(v.robot.root_view.get_root_transforms().numpy()[0,:3]-root[0,:3])),
                        object_drift_m=float(np.linalg.norm(v.payload.root_view.get_transforms().numpy()[0,:3]-obj[0,:3])),
                    )
                    path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--case", choices=CASES, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--visible", action="store_true")
    parser.add_argument("--impulse-input", action="store_true")
    parser.add_argument("--measure-drive", action="store_true")
    parser.add_argument("--full-balance", action="store_true")
    parser.add_argument("--amplitude-scale", type=float, default=1.)
    solver_group = parser.add_mutually_exclusive_group()
    solver_group.add_argument("--solver-iterations", type=int, nargs=2, metavar=("POSITION", "VELOCITY"))
    solver_group.add_argument("--restart-default-solver", action="store_true")
    args = parser.parse_args()
    capture = json.loads(args.capture.read_bytes())["first_touch_capture"]
    args.out.mkdir(parents=True, exist_ok=False)
    if args.impulse_input and args.case not in ("null_a", "null_b"):
        parser.error("--impulse-input requires a zero-input case")
    if not 0 < args.amplitude_scale <= 1:
        parser.error("--amplitude-scale must be in (0, 1]")
    if args.solver_iterations and not all(1 <= value <= 255 for value in args.solver_iterations):
        parser.error("--solver-iterations requires two values in [1, 255]")
    run(args.out.resolve(), capture, args.case, args.visible, args.impulse_input,
        args.measure_drive or args.full_balance, args.full_balance, args.amplitude_scale,
        args.solver_iterations, args.restart_default_solver)
