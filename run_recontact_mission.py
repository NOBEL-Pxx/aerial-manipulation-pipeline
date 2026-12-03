"""Full grasp acceptance with an isolated, recorded one-step prediction input."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from compare_first_touch_bases import trial
from first_touch_v18 import contact_views, contacts, state as touch_state
from probe_recontact_impulse import model, state
from replay_contact_event_window import restart
from validate_contact_transitions import force_clocks


def run(source, out, dose, visible, lateral_mm=0., grip_bias=0., direction_mode="legacy",
        ramp_frames=6, inspect_seconds=600., prediction_prefix=False, continuous=False,
        placement=False):
    source, out = source.resolve(), out.resolve()
    capture = json.loads((source/"summary.json").read_bytes())["first_touch_capture"]
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "recontact_mission"]
    if not visible:
        sys.argv.append("--headless")
    import auto_skill_v18 as v

    restart(v, None)
    v.STUB.yaw_follow = False
    origin = np.asarray(capture["after"]["payload"][:3])
    views = contact_views(v)
    status = None
    outcome = dict(dose_N=dose, passed=False, approach_replayed=False,
                   lateral_mm=lateral_mm, grip_bias_rad=grip_bias, direction_mode=direction_mode,
                   ramp_frames=ramp_frames, continuous=continuous, touch_snapshot_restored=not continuous)
    frame_log = []
    motion_log = []
    if visible:
        import carb.settings
        import omni.timeline
        import omni.ui as ui
        from isaacsim.core.rendering_manager import ViewportManager

        timeline = omni.timeline.get_timeline_interface()
        timeline.set_auto_update(False)
        carb.settings.get_settings().set_bool("/app/player/playSimulations", False)
        panel = ui.Window("Full Physical Grasp", width=540, height=185)
        with panel.frame, ui.VStack(spacing=5):
            ui.Label(f"90-degree mount | 0.5 s contact load {dose:+.3f} N")
            status = ui.Label("Starting approach")
            details = ui.Label("")
            motion_details = ui.Label("")
            ui.Label(f"Original capture logic | Correction ramp {ramp_frames} frames")

    def camera(offset, target):
        if visible:
            ViewportManager.set_camera_view("/OmniverseKit_Persp",
                eye=tuple(origin+offset), target=tuple(origin+target))

    def display(label, delay=.02):
        if status is None:
            return
        status.text = label
        f, m = v.contact_forces()
        details.text = (f"Fixed {f*1000:.1f} mN | Moving {m*1000:.1f} mN | "
                        f"Lift {(v.payload_pos()[2]-origin[2])*1000:.1f} mm")
        if motion_log:
            last = motion_log[-1]
            motion_details.text = (f"Command {last['command_mm']:+.2f} mm | "
                                   f"Jaw {last['jaw_displacement_mm']:+.2f} mm | "
                                   f"Closure margin {2-last['payload_displacement_mm']:+.2f} mm")
        v.sim.render()
        v.app.update()
        until = time.monotonic()+delay
        while v.app.is_running() and time.monotonic() < until:
            v.app.update()
            time.sleep(.008)

    def save():
        (out/"summary.json").write_text(json.dumps(outcome, indent=2), encoding="utf-8")
        print(outcome, flush=True)

    def approach():
        v.reset_trial()
        camera([1.75,-2.25,1.40], [-.15,-.75,.23])
        max_error = 0.
        last_tag = ""
        close_index = 0
        with (source/"trace.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                row = json.loads(line)
                tag = row["phase"]
                if tag != last_tag and tag in ("initial_approach", "close"):
                    camera([.48,-.60,.28], [-.12,0,.13])
                last_tag = tag
                v.flight.ref[:] = row["ref"]
                before = None
                if tag == "close" and continuous:
                    grip = float(v.read_state()[-1][5])
                    if close_index == 0:
                        v.guard.enabled = True
                        v.guard.target = grip
                    before = touch_state(v)
                    g = .95*max(0., 1-(close_index+1)/180)
                    v.sink.command_angle(v.Q_PRE[:5], v.guard.update(
                        v.channel.angle(g), grip, v.contact_forces()))
                elif tag == "close":
                    v.guard.enabled = True
                    v.sink.command_angle(v.Q_PRE[:5], row["grip_cmd_rad"])
                else:
                    v.sink.command(v.Q_PRE[:5], row["g"])
                v.apply_physics()
                max_error = max(max_error, float(np.linalg.norm(v.read_state()[0]-row["root"])))
                if row["frame"] % 12 == 0:
                    display(tag.removeprefix("initial_").replace("_", " ").title())
                if before is not None:
                    if max(v.contact_forces()) > .01:
                        outcome.update(approach_replayed=True, approach_max_error_mm=max_error*1000,
                                       first_touch_approach_frame=row["frame"])
                        return dict(before=before, after=touch_state(v), contacts=contacts(v, views),
                                    close_index=close_index)
                    close_index += 1
        outcome.update(approach_replayed=True, approach_max_error_mm=max_error*1000)
        return None

    axis = None
    touch_center = None
    touch_jaw = None
    command_mm = 0.
    direction_frame = None
    direction_sign = None
    direction_trace = []
    challenge_torques = []
    challenge_peak_attitude = 0.

    def observe(scene, k, _contact):
        nonlocal axis, touch_center, touch_jaw, challenge_peak_attitude
        challenge_torques.append(abs(float(scene.contact_torque())))
        challenge_peak_attitude = max(challenge_peak_attitude, float(np.degrees(
            np.max(np.abs(scene.read_state()[1][:2])))))
        if k == 0:
            axis = scene.tool_pose()["rf"][:, 0].copy()
            axis[2] = 0.
            axis /= np.linalg.norm(axis)
            touch_center = scene.payload_pos().copy()
            touch_jaw = scene.robot.data.body_com_pos_w.torch[0, scene.FIXED_BODY].numpy().copy()
        jaw = scene.robot.data.body_com_pos_w.torch[0, scene.FIXED_BODY].numpy()
        motion_log.append(dict(frame=k, command_mm=command_mm,
            jaw_displacement_mm=float(1000*((jaw-touch_jaw)@axis)),
            payload_displacement_mm=float(1000*np.linalg.norm(scene.payload_pos()-origin)),
            torque_Nm=challenge_torques[-1]))

    def challenge_control(scene, k, _env):
        nonlocal direction_frame, direction_sign, command_mm
        if not lateral_mm and not grip_bias:
            return
        if direction_mode == "estimated":
            displacement = float((scene.payload_pos()-touch_center)@axis)
            speed = float(scene.payload.data.root_lin_vel_w.torch[0].numpy()@axis)
            projected = displacement+2*scene.DT*speed
            if direction_sign is None and abs(projected) >= .00015:
                direction_sign = int(-np.sign(projected))
                direction_frame = k
            direction_trace.append(dict(frame=k, displacement_m=displacement, speed_m_s=speed,
                                        projected_m=projected, correction_sign=direction_sign))
            if direction_sign is None:
                return
        elif direction_frame is None:
            direction_sign = int(-np.sign(dose)) if direction_mode == "known" else 1
            direction_frame = k
        # Local fixed-finger motion into the disturbance, without moving the
        # flight reference. A damped Jacobian solve minimizes joint travel.
        data = scene.robot.data
        jac = data.body_com_jacobian_w.torch[0, scene.FIXED_BODY, :3, 6:].numpy()[:, scene.ids[:5]]
        ramp = min((k-direction_frame+1)/ramp_frames, 1.)
        command_mm = direction_sign*lateral_mm*ramp
        correction = np.linalg.solve(jac@jac.T+1e-4*np.eye(3),
                                     axis*(command_mm/1000))
        arm = scene.Q_PRE[:5]+np.clip(jac.T@correction, -.04, .04)
        grip = float(data.joint_pos.torch[0, scene.ids[5]])
        target = max(grip-.09, float(scene.sink.last[5])-grip_bias*ramp)
        scene.sink.command_angle(arm, target)

    def observe_input(scene, k):
        if k == 0:
            return
        pre = state(scene)
        force, torque, world = scene.robot.permanent_wrench_composer.get_forces_and_torques()
        rotation = np.eye(3) if world else scene.rotation(np.asarray(pre["root"][3:7]))
        frame_log.append(dict(frame=k, pre=pre, model=model(scene), target=scene.sink.last.tolist(),
            base_wrench_world=np.r_[rotation@force.numpy()[0,0], rotation@torque.numpy()[0,0]].tolist(),
            payload_force_world=(dose*axis).tolist()))

    def sample():
        force = v.contact_forces()
        root, euler, *_ = v.read_state()
        obj = v.payload_pos()
        pose = v.tool_pose()
        local = (obj-pose["pf"])@pose["rf"]
        torque = abs(v.contact_torque())
        if max(force) > 4 or np.max(np.abs(euler[:2])) > np.radians(15):
            raise RuntimeError("Force or attitude safety limit")
        return dict(force_N=force, obj=obj.tolist(), local=local.tolist(), torque_Nm=float(torque),
                    height_error_mm=float(1000*(root[2]-v.flight.ref[2])))

    try:
        if continuous:
            live = approach()
            if live is None:
                outcome["reason"] = "No live first touch during approach"
                return
            capture = live
            origin = np.asarray(live["after"]["payload"][:3])
        elif visible:
            approach()
            restart(v, None)
            views = contact_views(v)
        if not continuous:
            v.flight.yaw_des = float(Rotation.from_quat(capture["before"]["root"][3:7]).as_euler("xyz")[2])
            v.flight.yaw_init_done = True
            v.flight.yaw_rate_cmd = v.flight.yaw_rate_des = 0.
        camera([.20,-.31,.15], [-.045,0,.01])
        def stop(row):
            if np.linalg.norm(np.subtract(row["obj"], origin)) > .002:
                outcome["reason"] = "Closure travel exceeded 2 mm"
            elif challenge_torques[-1] > .05 or challenge_peak_attitude > 15:
                outcome["reason"] = "Closure torque or attitude limit"
            return "reason" in outcome

        replay = trial(v, capture, "underactuated", dose, views,
                       lambda k: display(f"Contact challenge | Frame {k}/30", .11),
                       detailed=True, observe=observe, observe_input=observe_input,
                       frames=3 if prediction_prefix else 30,
                       intervention=None if prediction_prefix else challenge_control,
                       live_touch=continuous, stop_after_step=stop if continuous else None)
        if prediction_prefix:
            if not replay["match"]["valid"] or replay["aborted"]:
                raise RuntimeError("Prefix first touch is outside coverage")
            (out/"prefix.json").write_text(json.dumps(dict(frames=frame_log,
                trial=dict(rows=replay["rows"][:2]))), encoding="utf-8")
            return
        trace = [r["force_N"] for r in replay["rows"] if not r["aborted"]]
        outcome.update(contact=force_clocks(trace, 30), matched=replay["match"],
                       aborted=replay["aborted"], first_side=list(replay["touch_force_N"]))
        outcome.update(direction_frame=direction_frame, correction_sign=direction_sign)
        outcome["correction_full_command_frame"] = (None if direction_frame is None
                                                     else direction_frame+ramp_frames-1)
        (out/"challenge.json").write_text(json.dumps(dict(group=source.name, dose=dose, dt=v.DT,
                                                       frames=frame_log, trial=replay,
                                                       direction_trace=direction_trace, motion=motion_log),
                                                       separators=(",", ":")), encoding="utf-8")
        if not replay["match"]["valid"] or replay["aborted"]:
            outcome["reason"] = "Outside matched moving-first challenge coverage"
            return
        outcome["challenge_peak_torque_Nm"] = max(challenge_torques)
        outcome["challenge_peak_jaw_displacement_mm"] = max(
            abs(row["jaw_displacement_mm"]) for row in motion_log)
        outcome["challenge_peak_attitude_deg"] = challenge_peak_attitude
        travel = [float(np.linalg.norm(np.subtract(row["obj"], origin))*1000) for row in replay["rows"]]
        outcome["challenge_peak_travel_mm"] = max(travel)
        outcome["closure_peak_travel_mm"] = max(travel)
        outcome["first_over_2mm"] = next((i for i, x in enumerate(travel, 1) if x > 2), None)
        outcome["challenge_frames"] = len(trace)
        if continuous and "reason" in outcome:
            v.payload.permanent_wrench_composer.reset()
            return
        if outcome["first_over_2mm"] is not None:
            outcome["reason"] = "Original closure travel limit during challenge"
            return
        if max(challenge_torques) > .05 or challenge_peak_attitude > 15 or any(max(f)>4 for f in trace):
            outcome["reason"] = "Original closure torque limit during challenge"
            return
        streak = 0
        for f in reversed(trace):
            if min(f) <= .01:
                break
            streak += 1
        # The temporary disturbance ends after 30 frames. Original sustained
        # bilateral force, travel and torque checks govern permission to lift.
        v.payload.permanent_wrench_composer.reset()
        for j in range(30, 360-capture["close_index"]-1):
            g = .95*max(0., 1-(capture["close_index"]+j+2)/180)
            grip = float(v.read_state()[-1][5])
            v.sink.command_angle(v.Q_PRE[:5], v.guard.update(v.channel.angle(g), grip, v.contact_forces()))
            v.apply_physics()
            row = sample()
            distance_mm = float(np.linalg.norm(np.subtract(row["obj"], origin))*1000)
            outcome["closure_peak_travel_mm"] = max(outcome["closure_peak_travel_mm"], distance_mm)
            streak = streak+1 if min(row["force_N"]) > .01 else 0
            if j % 5 == 0:
                display(f"Closing | Bilateral hold {streak}/30 frames")
            if distance_mm > 2 or row["torque_Nm"] > .05:
                outcome["reason"] = "Original closure travel or torque limit"
                return
            if streak >= 30:
                break
        if streak < 30:
            outcome["reason"] = "Original closure gate did not confirm"
            return
        outcome["lift_started"] = True
        camera([.46,-.63,.34], [-.12,0,.23])
        start, requested = v.flight.ref.copy(), v.channel.angle(g)
        lift_rows, hold = [], []
        for i in range(420):
            u = min(1., (i+1)/240)
            v.flight.ref[:] = start+[0., 0., .12*u*u*(3-2*u)]
            grip = float(v.read_state()[-1][5])
            v.sink.command_angle(v.Q_PRE[:5], v.guard.update(requested, grip, v.contact_forces()))
            v.apply_physics()
            row = sample()
            lift_rows.append(row)
            if i >= 240:
                hold.append(row)
            if i % 4 == 0:
                display("Lifting" if i < 240 else f"Holding | {(i-240)*v.DT:.1f}/3.0 s", .038)
        local = np.array([r["local"] for r in hold])
        lift = (min(r["obj"][2] for r in hold)-origin[2])*1000
        slip = float(np.linalg.norm(local-local[0], axis=1).max()*1000)
        fraction = float(np.mean([min(r["force_N"]) > .01 for r in hold]))
        outcome.update(passed=bool(lift >= 80 and slip < 5 and fraction > .95),
                       lift_mm=float(lift), slip_mm=slip, hold_s=len(hold)*v.DT,
                       bilateral_hold_fraction=fraction,
                       peak_force_N=max(max(r["force_N"]) for r in lift_rows),
                       hold_height_peak_mm=max(abs(r["height_error_mm"]) for r in hold))
        (out/"lift.json").write_text(json.dumps(lift_rows), encoding="utf-8")
        if placement and outcome["passed"]:
            from continuous_placement import place

            camera([.80,-.75,.38], [.30,0,.12])
            placement_result, placement_rows = place(v, requested, sample, display)
            outcome.update(placement_result)
            outcome["passed"] = placement_result["placement_passed"]
            (out/"placement.json").write_text(json.dumps(placement_rows), encoding="utf-8")
    except Exception:
        import traceback

        outcome["reason"] = "Execution error"
        outcome["traceback"] = traceback.format_exc()
        print(outcome["traceback"], flush=True)
        raise
    finally:
        save()
        if visible:
            v.sim.pause()
            timeline.pause()
            display(("PASS | Placement verified" if placement else "PASS | Physical lift and hold")
                    if outcome["passed"] else "STOPPED | "+outcome.get("reason",
                        outcome.get("placement_reason", "Acceptance incomplete")))
            end = time.monotonic()+inspect_seconds
            while v.app.is_running() and time.monotonic() < end:
                v.app.update()
                time.sleep(.01)
        v.app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--dose", type=float, required=True)
    parser.add_argument("--visible", action="store_true")
    parser.add_argument("--lateral-mm", type=float, default=0.)
    parser.add_argument("--grip-bias", type=float, default=0.)
    parser.add_argument("--direction-mode", choices=("legacy", "known", "estimated"), default="legacy")
    parser.add_argument("--ramp-frames", type=int, default=6)
    parser.add_argument("--inspect-seconds", type=float, default=600.)
    parser.add_argument("--prediction-prefix", action="store_true")
    parser.add_argument("--continuous", action="store_true")
    parser.add_argument("--placement", action="store_true")
    args = parser.parse_args()
    if args.ramp_frames < 1 or args.inspect_seconds < 0:
        parser.error("Ramp frames must be positive and inspection time nonnegative")
    args.out.mkdir(parents=True, exist_ok=False)
    try:
        run(args.source, args.out, args.dose, args.visible, args.lateral_mm, args.grip_bias,
            args.direction_mode, args.ramp_frames, args.inspect_seconds, args.prediction_prefix,
            args.continuous, args.placement)
    finally:
        if (args.out/"summary.json").is_file():
            result = json.loads((args.out/"summary.json").read_bytes())
            if result.get("reason") == "Execution error":
                sys.exit(1)
