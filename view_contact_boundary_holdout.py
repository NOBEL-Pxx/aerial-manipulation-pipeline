"""Show one scored, held-out contact-boundary trial in Isaac Sim."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from collect_contact_boundary import transformed
from compare_first_touch_bases import trial
from compare_contact_boundary_models import events
from contact_boundary_protocol import GROUPS, split
from first_touch_v18 import contact_views
from replay_contact_event_window import restart


def run(out, capture, group, dose, score, as_captured=False, frame_audit=None,
        transitions=None, local_reset=None, impulse_audit=None, implicit_prediction=None):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "boundary_holdout_view"]
    import auto_skill_v18 as v
    import carb.settings
    import omni.timeline
    import omni.ui as ui
    from isaacsim.core.rendering_manager import ViewportManager

    try:
        restart(v, None)
        case = capture if as_captured else transformed(capture, *GROUPS[group])
        v.STUB.yaw_follow = not as_captured
        v.flight.yaw_des = float(Rotation.from_quat(case["before"]["root"][3:7]).as_euler("xyz")[2])
        v.flight.yaw_init_done = True
        v.flight.yaw_rate_cmd = v.flight.yaw_rate_des = 0.
        timeline = omni.timeline.get_timeline_interface()
        timeline.set_auto_update(False)
        carb.settings.get_settings().set_bool("/app/player/playSimulations", False)
        fixed_heads = "fixed_arrival" in score["cells"]
        modes = fixed_heads or "forecast_frames" not in score["cells"]["30"]["loss"]
        panel = ui.Window("Held-out First Touch", width=660,
                          height=350 if (local_reset is not None or impulse_audit is not None
                                         or implicit_prediction is not None)
                          else 290 if modes else 180)
        with panel.frame, ui.VStack(spacing=5):
            ui.Label(f"{group} | Object load {dose:+.3f} N")
            status = ui.Label("Replaying first touch")
            calls = score["cells"] if fixed_heads else score["cells"]["30"]
            has_transition_head = "recontact" in calls
            prospective = fixed_heads and "prior_gate" in calls["fixed_arrival"]["predicted_frames"]
            model_names = (("baseline", "candidate") if transitions is not None else
                           ("ordinary", "graph_on", "graph_off") if frame_audit is not None else
                           ("global_ordinary", "prior_gate", "repaired_gate") if prospective else
                           ("global_ordinary", "independent_ungated", "fixed_gate_ordinary",
                            "fixed_gate_graph") if fixed_heads else
                           ("global_ordinary", "force_switched_graph", "independent_transitions")
                           if has_transition_head else
                           ("global_ordinary", "global_graph_off", "global_graph_on",
                            "mode_ordinary", "mode_graph_off", "mode_graph_on")
                           if modes else ("physics", "ordinary", "causalphi_mask"))
            key = "predicted_frames" if modes else "forecast_frames"
            for model in model_names:
                loss = calls["fixed_arrival" if fixed_heads else "loss"][key].get(model)
                capture_frame = calls["capture"][key].get(model)
                contact = (f" | Loss {transitions['forecasts'][model]['clocks']['loss']}"
                           f" | Recontact {transitions['forecasts'][model]['clocks']['recontact']}"
                           if transitions is not None else
                           f" | Recontact {calls['recontact'][key].get(model)}"
                           if has_transition_head else "")
                event_label = "Fixed arrival" if fixed_heads else "Unload"
                ui.Label(f"{model} | {event_label} {loss}{contact} | Capture {capture_frame}")
            if frame_audit is not None:
                ui.Label("Frozen predictions | captured approach, default PhysX solver")
                ui.Label("At the forecast capture window, compare both fingers with 10 mN.")
                force_label = ui.Label("")
            if transitions is not None:
                transition_label = ui.Label("PhysX moving-finger transitions pending")
            if local_reset is not None:
                local = local_reset["forecasts"]["local"]
                first = local_reset["inputs"]["local"]["first_forecast_frame"]
                ui.Label(f"Local reset | First forecast frame {first} | Capture {local['clocks']['capture']}")
                reset_force_label = ui.Label("")
            if impulse_audit is not None:
                frame = impulse_audit["frame"]
                ui.Label(f"Matched one-step impulse audit | Frame {frame}")
                for mode in ("nominal", "drive_off"):
                    fixed, moving = np.asarray(impulse_audit[mode]["force_N"])*1000
                    ui.Label(f"{mode} | Fixed {fixed:.1f} mN | Moving {moving:.1f} mN")
            if implicit_prediction is not None:
                if "frames" in implicit_prediction:
                    ui.Label("Rolling one-step forecast | PhysX / frozen 2-D / gap transport")
                    captures = implicit_prediction["predicted_capture"]
                    ui.Label(f"Capture frame | {implicit_prediction['actual_capture']} / "
                             f"{captures['frozen']} / {captures['transported']}")
                    moving = implicit_prediction["predicted_first_moving_load_after_loss"]
                    ui.Label(f"First moving load after loss | "
                             f"{implicit_prediction['actual_first_moving_load_after_loss']} / "
                             f"{moving['frozen']} / {moving['transported']}")
                else:
                    ui.Label(f"One-step forecast | Frame {implicit_prediction['frame']} | Fixed / Moving")
                    forecasts = implicit_prediction["forecasts"]
                    if "geometry" in implicit_prediction:
                        model, label = "transported", "2-D with gap transport"
                        gaps = [step["gap_m"]*1e6 for step in implicit_prediction["geometry"][:3]]
                        ui.Label(f"Moving gap | {gaps[0]:.1f} / {gaps[1]:.1f} / {gaps[2]:.1f} um")
                    elif "support_and_jaws_2d" in forecasts["nominal"]:
                        model, label = "support_and_jaws_2d", "2-D Coulomb"
                    else:
                        model, label = "implicit_drive", "Implicit"
                    for branch in ("nominal", "drive_off"):
                        actual = np.asarray(implicit_prediction["measured"][branch]["force_N"])*1000
                        predicted = np.asarray(forecasts[branch][model]["force_N"])*1000
                        ui.Label(f"{branch} | PhysX {actual[0]:.1f}/{actual[1]:.1f} mN"
                                 f" | {label} {predicted[0]:.1f}/{predicted[1]:.1f} mN")
        obj = np.asarray(case["after"]["payload"][:3])
        ViewportManager.set_camera_view("/OmniverseKit_Persp",
            eye=tuple(obj+[.58,-.68,.36]), target=tuple(obj+[-.14,0,.15]))

        def show(frame):
            status.text = f"Running | Frame {frame}/30"
            if transitions is not None:
                fixed_force, moving_force = v.contact_forces()
                transition_label.text = (f"PhysX force | Fixed {fixed_force*1000:.1f} mN"
                                         f" | Moving {moving_force*1000:.1f} mN")
            v.sim.render()
            v.app.update()

        row = trial(v, case, "underactuated", dose, contact_views(v), show, detailed=True, frames=30)
        valid_forces = [r["force_N"] for r in row["rows"] if not r["aborted"]]
        if fixed_heads:
            from validate_fixed_arrival import event_times

            event = event_times(valid_forces)
        elif has_transition_head:
            from validate_contact_transitions import force_clocks

            event = force_clocks(valid_forces, 30)
        else:
            event = events(valid_forces, 30)
        status.text = ((f"PAUSED | PhysX fixed arrival {event['fixed_arrival']} | " if fixed_heads
                       else f"PAUSED | PhysX unload {event['loss']} | ")
                       + (f"Recontact {event['recontact']} | " if has_transition_head else "")
                       + f"Capture {event['capture']}")
        if frame_audit is not None:
            hit = frame_audit["predicted"]["ordinary"]["capture"]
            if hit is not None and len(valid_forces) >= hit:
                fixed, moving = np.asarray(valid_forces[hit-3:hit]).T*1000
                force_label.text = (f"Frames {hit-2}-{hit} | PhysX peak: "
                                    f"fixed {max(fixed):.1f} mN / moving {max(moving):.1f} mN")
        if transitions is not None:
            from validate_contact_transitions import force_clocks

            clocks = force_clocks(valid_forces, 30)
            event.update(clocks)
            transition_label.text = f"PhysX | Loss {clocks['loss']} | Recontact {clocks['recontact']}"
        if local_reset is not None and len(valid_forces) >= first:
            fixed, moving = np.asarray(valid_forces[first-1])*1000
            predicted_fixed, predicted_moving = np.asarray(local["force_N"][first-1])*1000
            reset_force_label.text = (f"Frame {first} force | PhysX {fixed:.1f}/{moving:.1f} mN"
                                      f" | Local {predicted_fixed:.1f}/{predicted_moving:.1f} mN")
        v.sim.pause()
        timeline.pause()
        robot = v.robot.root_view.get_root_transforms().numpy().copy()
        obj = v.payload.root_view.get_transforms().numpy().copy()
        result = dict(group=group, load_N=dose, events=event, score=score, trial=row)
        path = out/"replay.json"
        path.write_text(json.dumps(result, indent=2), encoding="utf-8")
        start = time.monotonic()
        while v.app.is_running() and time.monotonic()-start < 180:
            if timeline.is_playing():
                timeline.pause()
            v.app.update()
            if "inspection" not in result and time.monotonic()-start >= 5:
                result["inspection"] = dict(
                    paused=not timeline.is_playing(),
                    root_drift_m=float(np.linalg.norm(v.robot.root_view.get_root_transforms().numpy()[0,:3]-robot[0,:3])),
                    object_drift_m=float(np.linalg.norm(v.payload.root_view.get_transforms().numpy()[0,:3]-obj[0,:3])))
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
    parser.add_argument("--scores", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--group", required=True)
    parser.add_argument("--as-captured", action="store_true")
    parser.add_argument("--dose", type=float, required=True)
    parser.add_argument("--frame-audit", type=Path)
    parser.add_argument("--moving-transitions", action="store_true")
    parser.add_argument("--recontact-reset", type=Path)
    parser.add_argument("--recontact-impulse", type=Path)
    parser.add_argument("--implicit-prediction", type=Path)
    parser.add_argument("--section", choices=("fresh", "prior", "frozen_prior_gate", "train_only_gate", "prospective"))
    args = parser.parse_args()
    if not args.as_captured and (args.group not in GROUPS or split(args.group) != "test"):
        parser.error("Choose a held-out group, or use --as-captured with its independent snapshot")
    capture = json.loads(args.capture.read_bytes())["first_touch_capture"]
    score = json.loads(args.scores.read_bytes())
    predictions = (score["episodes"] if args.moving_transitions else
                   score[args.section].get("trials", score[args.section].get("episodes"))
                   if args.section else score["predictions"])
    row = next(p for p in predictions if p["group"]==args.group and p["load_N"]==args.dose)
    transitions = None
    if args.moving_transitions:
        transitions = row
        row = dict(cells={metric: dict(predicted_frames={
            name: forecast["clocks"][metric] for name, forecast in transitions["forecasts"].items()})
            for metric in ("fixed_arrival", "capture")})
    audit = None
    if args.frame_audit is not None:
        audit = next(p for p in json.loads(args.frame_audit.read_bytes())["episodes"]
                     if p["group"] == args.group and p["load_N"] == args.dose)
        for metric, cell in row["cells"].items():
            cell["predicted_frames"] = {name: value[metric] for name, value in audit["predicted"].items()}
    local_reset = None
    if args.recontact_reset is not None:
        local_reset = next(p["by_setting"]["default"] for p in
                           json.loads(args.recontact_reset.read_bytes())["episodes"]
                           if p["group"] == args.group and p["load_N"] == args.dose)
        if local_reset["inputs"]["local"] is None:
            parser.error("Choose a trial with an available local reset forecast")
    impulse = None if args.recontact_impulse is None else json.loads(args.recontact_impulse.read_bytes())
    if impulse is not None and (impulse["group"], impulse["load_N"], impulse["setting"]) != (
            args.group, args.dose, "default"):
        parser.error("Impulse audit must match the group, dose and default solver")
    implicit = None
    if args.implicit_prediction is not None:
        loaded = json.loads(args.implicit_prediction.read_bytes())
        if "cases" in loaded:
            implicit = next(p for p in loaded["cases"]
                            if (p["group"], p["setting"]) == (args.group, "default")
                            and (p["anchor"] == "sustained" or "geometry" in p))
            if args.dose != -.139:
                parser.error("The implicit-drive audit uses the -0.139 N critical load")
        else:
            implicit = next(p for p in loaded["episodes"]
                            if (p["group"], p["setting"], p["load_N"]) ==
                            (args.group, "default", args.dose))
    args.out.mkdir(parents=True, exist_ok=False)
    run(args.out.resolve(), capture, args.group, args.dose, row, args.as_captured,
        audit, transitions, local_reset, impulse, implicit)
