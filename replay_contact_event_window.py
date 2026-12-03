"""Replay two archived contact event regimes with comparable solver restarts."""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

from compare_first_touch_bases import trial
from first_touch_v18 import contact_views, manifold


LOADS = {"loss": -.16, "hold": .12}
SETTINGS = {"default": None, "32_8": (32, 8), "64_16": (64, 16)}


def restart(v, settings):
    from pxr import PhysxSchema, UsdPhysics

    v.sim.stop()
    scenes = [prim for prim in v.sim.stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
    if len(scenes) != 1:
        raise RuntimeError("Expected exactly one physics scene")
    api = PhysxSchema.PhysxSceneAPI.Apply(scenes[0])
    attributes = (api.GetMinPositionIterationCountAttr(), api.GetMaxPositionIterationCountAttr(),
                  api.GetMinVelocityIterationCountAttr(), api.GetMaxVelocityIterationCountAttr())
    before = [attr.Get() for attr in attributes]
    expected = before
    if settings is not None:
        p, v_count = settings
        expected = [p, p, v_count, v_count]
        for attr, value in zip(attributes, expected, strict=True):
            attr.Set(value)
    v.sim.reset()
    v.scene.reset()
    actual = [attr.Get() for attr in attributes]
    if actual != expected:
        raise RuntimeError(f"Solver iteration bounds differ: {actual} vs {expected}")
    return before, actual


def run(out, capture, setting, condition, visible):
    sys.argv = [sys.argv[0], "--out", str(out), "--tag", "event_window"]
    if not visible:
        sys.argv.append("--headless")
    import auto_skill_v18 as v
    from isaaclab_physx.physics import PhysxManager

    support = {}
    panel = None

    def observe(scene, frame, _contacts):
        obj = scene.payload.data.root_com_state_w.torch[0].numpy()
        support[str(frame)] = manifold(support_view, scene.DT, obj, np.zeros(13))

    def show(frame):
        fixed, moving = v.contact_forces()
        label.text = f"Frame {frame:02d}/30 | Fixed {fixed*1000:.1f} | Moving {moving*1000:.1f} mN"
        v.sim.render()
        v.app.update()

    try:
        before, after = restart(v, SETTINGS[setting])
        views = contact_views(v)
        support_view = PhysxManager.get_physics_sim_view().create_rigid_contact_view(
            "/World/envs/env_0/Payload", filter_patterns=["/World/GraspPost"],
            max_contact_data_count=64)
        if visible:
            import carb.settings
            import omni.timeline
            import omni.ui as ui
            from isaacsim.core.rendering_manager import ViewportManager

            timeline = omni.timeline.get_timeline_interface()
            timeline.set_auto_update(False)
            carb.settings.get_settings().set_bool("/app/player/playSimulations", False)
            panel = ui.Window("Contact Event | 30 Frames", width=450, height=145)
            with panel.frame, ui.VStack(spacing=5):
                ui.Label(f"{setting} | {condition} | object force {LOADS[condition]:+.2f} N")
                label = ui.Label("Replaying matched first touch")
                detail = ui.Label("")
            obj = np.asarray(capture["after"]["payload"][:3])
            ViewportManager.set_camera_view("/OmniverseKit_Persp",
                eye=tuple(obj+[.58,-.68,.36]), target=tuple(obj+[-.14,0,.15]))
        row = trial(v, capture, "underactuated", LOADS[condition], views, show if visible else None,
                    detailed=True, observe=observe, frames=30)
        result = dict(setting=setting, condition=condition, iteration_before=before,
                      iteration_after=after, support=support, dt=v.DT, trial=row)
        path = out/"episode.json"
        path.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(setting, condition, row["match"], "steps", len(row["rows"]), flush=True)
        if panel is not None:
            from score_contact_event_window import summarize

            outcome = summarize(result, 30)
            detail.text = f"PAUSED | sustained unload: {outcome['loss_onset_frame']}"
            v.sim.pause()
            timeline.pause()
            root0 = v.robot.root_view.get_root_transforms().numpy().copy()
            obj0 = v.payload.root_view.get_transforms().numpy().copy()
            start = time.monotonic()
            while v.app.is_running() and time.monotonic()-start < 180:
                if timeline.is_playing():
                    timeline.pause()
                v.app.update()
                if "inspection" not in result and time.monotonic()-start >= 5:
                    root = v.robot.root_view.get_root_transforms().numpy()
                    obj = v.payload.root_view.get_transforms().numpy()
                    result["inspection"] = dict(paused=not timeline.is_playing(),
                        root_drift_m=float(np.linalg.norm(root[0,:3]-root0[0,:3])),
                        object_drift_m=float(np.linalg.norm(obj[0,:3]-obj0[0,:3])))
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
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--setting", choices=SETTINGS, required=True)
    parser.add_argument("--condition", choices=LOADS, required=True)
    parser.add_argument("--visible", action="store_true")
    args = parser.parse_args()
    capture = json.loads(args.capture.read_bytes())["first_touch_capture"]
    args.out.mkdir(parents=True, exist_ok=False)
    run(args.out.resolve(), capture, args.setting, args.condition, args.visible)
