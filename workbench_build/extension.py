import asyncio
import json
import os

import carb.settings
import omni.ext
import omni.kit.app
import omni.ui as ui
import omni.usd
from isaacsim.core.rendering_manager import ViewportManager

from .controller import MountedGraspController


PROJECT_DIR = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat"
ASSET_PATH = os.path.join(PROJECT_DIR, "assets", "mounted_arl_so101_down.usd")
AUTO_TEST_SETTING = "/exts/qingmiao.aerial_grasp_workbench/autoTest"
AUTO_RUN_SETTING = "/exts/qingmiao.aerial_grasp_workbench/autoRun"


class Extension(omni.ext.IExt):
    """Persistent, non-blocking workbench for the aerial grasping project."""

    def on_startup(self, ext_id):
        self._ext_id = ext_id
        self._task = None
        self._controller = None
        self._checkpoint_waiting = False
        self._manual_paused = False
        self._selected_mode = "dcc_v1"
        self._ab_results = {}
        self._auto_test = carb.settings.get_settings().get_as_bool(AUTO_TEST_SETTING)
        self._auto_run = carb.settings.get_settings().get_as_string(AUTO_RUN_SETTING) or "ab"
        self._window = ui.Window(
            "Aerial Grasp Workbench",
            width=430,
            height=750,
            visible=True,
            dockPreference=ui.DockPreference.LEFT_BOTTOM,
        )
        self._build_ui()
        if self._auto_test:
            self._task = asyncio.ensure_future(self._automatic_acceptance())
        else:
            self._task = asyncio.ensure_future(self._initial_load())

    def on_shutdown(self):
        if self._controller is not None:
            self._controller.stop()
        if self._task and not self._task.done():
            self._task.cancel()
        self._task = None
        self._controller = None
        self._window = None

    def _build_ui(self):
        with self._window.frame:
            with ui.VStack(spacing=8, height=0):
                ui.Label("Aerial Manipulator / Grasping", height=30, style={"font_size": 20})
                ui.Label(
                    "Persistent workbench for mount inspection, frame-driven grasp control, and staged acceptance.",
                    word_wrap=True,
                    height=52,
                )
                ui.Separator()
                self._status = ui.Label("Initializing...", word_wrap=True, height=58)

                with ui.HStack(height=38, spacing=6):
                    self._prepare_button = ui.Button(
                        "1. Prepare Scene", clicked_fn=self._request_prepare)
                    self._reset_button = ui.Button(
                        "Reset", clicked_fn=self._request_reset, enabled=False)

                with ui.HStack(height=38, spacing=6):
                    self._run_button = ui.Button(
                        "2. Run DCC v1", clicked_fn=self._request_run, enabled=False)
                    self._pause_button = ui.Button(
                        "Pause", clicked_fn=self._toggle_pause, enabled=False)

                with ui.HStack(height=38, spacing=6):
                    self._baseline_button = ui.Button(
                        "Run Baseline", clicked_fn=self._request_baseline, enabled=False)
                    self._ab_button = ui.Button(
                        "Baseline / DCC A/B", clicked_fn=self._request_ab, enabled=False)

                with ui.HStack(height=38, spacing=6):
                    self._allocator_button = ui.Button(
                        "Run CoM Allocator", clicked_fn=self._request_allocator, enabled=False)
                    self._allocator_ab_button = ui.Button(
                        "DCC / Allocator A/B", clicked_fn=self._request_allocator_ab,
                        enabled=False)

                self._continue_button = ui.Button(
                    "Confirm View and Continue",
                    height=42,
                    clicked_fn=self._continue_checkpoint,
                    enabled=False,
                )

                ui.Separator()
                ui.Label("Six-Phase Progress", height=24, style={"font_size": 16})
                self._phase = ui.Label(
                    "Not started\n"
                    "1 UAV hover / calibrate  ->  2 Vision + fixed hover\n"
                    "3 Arm-only descent  ->  4 Arm-only entry\n"
                    "5 Close gripper  ->  6 Arm-only lift / carry",
                    word_wrap=True,
                    height=88,
                )

                ui.Separator()
                ui.Label("Inspection Views", height=24, style={"font_size": 16})
                with ui.HStack(height=36, spacing=6):
                    ui.Button("Overview", clicked_fn=self._run_view)
                    ui.Button("Underbody", clicked_fn=self._bottom_view)
                    ui.Button("Top", clicked_fn=self._top_view)
                ui.Button(
                    "Inspect Combined Asset Only",
                    height=34,
                    clicked_fn=self._request_load,
                )
                ui.Label(
                    "Checkpoints: A after descent, B before closing, C after closing. Physics pauses for confirmation.",
                    word_wrap=True,
                    height=54,
                    style={"color": 0xFFB8C8D8},
                )

    def _set_status(self, text):
        if self._status:
            self._status.text = text
        if self._phase and text and text[0:1] in "123456" and text[1:3] == "/6":
            self._phase.text = text

    def _set_idle_buttons(self, prepared=False):
        self._prepare_button.enabled = True
        self._reset_button.enabled = prepared
        self._run_button.enabled = prepared
        self._baseline_button.enabled = True
        self._ab_button.enabled = True
        self._allocator_button.enabled = True
        self._allocator_ab_button.enabled = True
        self._pause_button.enabled = False
        self._pause_button.text = "Pause"
        self._continue_button.enabled = False
        self._manual_paused = False
        self._checkpoint_waiting = False

    def _launch(self, coroutine):
        if self._task is not None and not self._task.done():
            return
        self._task = asyncio.ensure_future(coroutine)

    def _request_load(self):
        self._launch(self._load_asset())

    def _request_prepare(self):
        self._launch(self._prepare_scene())

    def _request_run(self):
        self._launch(self._run_sequence("dcc_v1"))

    def _request_baseline(self):
        self._launch(self._run_sequence("baseline"))

    def _request_ab(self):
        self._launch(self._run_ab())

    def _request_allocator(self):
        self._launch(self._run_sequence("com_allocator_v1"))

    def _request_allocator_ab(self):
        self._launch(self._run_allocator_ab())

    def _request_reset(self):
        self._launch(self._reset_scene())

    async def _stop_current_run(self):
        if self._controller is not None:
            self._controller.stop()
        await omni.kit.app.get_app().next_update_async()

    async def _load_asset(self):
        await self._stop_current_run()
        self._controller = None
        try:
            from isaaclab.sim import SimulationContext
            if SimulationContext.instance() is not None:
                SimulationContext.clear_instance()
                await omni.kit.app.get_app().next_update_async()
        except Exception:
            pass
        if not os.path.isfile(ASSET_PATH):
            self._set_status("Asset not found: " + ASSET_PATH)
            return
        self._set_status("Loading combined asset...")
        success, error = await omni.usd.get_context().open_stage_async(ASSET_PATH)
        if not success:
            self._set_status("Load failed: " + str(error))
            return
        for _ in range(4):
            await omni.kit.app.get_app().next_update_async()
        self._asset_view()
        self._phase.text = "Static mount inspection; calibration remains unchanged"
        self._set_status("Loaded: UAV plus calibrated mounted arm")
        self._set_idle_buttons(prepared=False)

    async def _initial_load(self):
        # The extension is enabled slightly before Kit finishes opening its
        # default stage.  Delay only the automatic first load; button actions
        # remain immediate once the application is ready.
        for _ in range(300):
            await omni.kit.app.get_app().next_update_async()
        await self._load_asset()

    async def _prepare_scene(self, control_mode=None):
        if control_mode is not None:
            self._selected_mode = control_mode
        await self._stop_current_run()
        self._prepare_button.enabled = False
        self._run_button.enabled = False
        self._reset_button.enabled = False
        self._baseline_button.enabled = False
        self._ab_button.enabled = False
        self._allocator_button.enabled = False
        self._allocator_ab_button.enabled = False
        self._continue_button.enabled = False
        self._phase.text = "Preparing physics scene..."
        self._controller = MountedGraspController(
            self._set_status, self._on_checkpoint, self._selected_mode)
        try:
            await self._controller.setup()
        except Exception as exc:
            self._set_status("Preparation failed: %s" % exc)
            import traceback
            traceback.print_exc()
            self._set_idle_buttons(prepared=False)
            return False
        self._run_view()
        self._phase.text = "Ready: %s controller is waiting" % self._controller.mode_label
        self._set_idle_buttons(prepared=True)
        return True

    async def _reset_scene(self):
        self._set_status("Resetting grasp scene...")
        await self._prepare_scene()

    async def _run_sequence(self, control_mode=None):
        requested_mode = control_mode or self._selected_mode
        if (self._controller is None or not self._controller.ready
                or self._controller.control_mode != requested_mode):
            if not await self._prepare_scene(requested_mode):
                return None
        self._prepare_button.enabled = False
        self._run_button.enabled = False
        self._reset_button.enabled = False
        self._baseline_button.enabled = False
        self._ab_button.enabled = False
        self._allocator_button.enabled = False
        self._allocator_ab_button.enabled = False
        self._pause_button.enabled = True
        self._continue_button.enabled = False
        self._run_view()
        result = await self._controller.run()
        self._pause_button.enabled = False
        self._continue_button.enabled = False
        self._prepare_button.enabled = True
        self._reset_button.enabled = True
        self._baseline_button.enabled = True
        self._ab_button.enabled = True
        self._allocator_button.enabled = True
        self._allocator_ab_button.enabled = True
        self._manual_paused = False
        self._checkpoint_waiting = False
        if result is not None:
            self._phase.text = (
                "Complete: %s\nEntry %.1f mm / center error %.1f mm\nLift %.3f m / carry %.3f m / UAV max error %.1f mm"
                % ("SUCCESS" if result["success"] else "FAILED",
                   1000.0 * result["entry_gap"],
                   1000.0 * result["center_distance"],
                   result["lift"], result["carry"],
                   1000.0 * result.get("max_root_error", 0.0))
            )
        return result

    async def _run_ab(self):
        self._ab_results = {}
        self._phase.text = "A/B 1 of 2: running frozen baseline controller"
        baseline = await self._run_sequence("baseline")
        if baseline is None:
            return None
        self._ab_results["baseline"] = baseline
        self._set_status(
            "A/B baseline complete: max error %.1f mm; preparing DCC v1..."
            % (1000.0 * baseline["max_root_error"]))
        for _ in range(120):
            await omni.kit.app.get_app().next_update_async()

        self._phase.text = "A/B 2 of 2: running DCC v1 controller"
        dcc = await self._run_sequence("dcc_v1")
        if dcc is None:
            return None
        self._ab_results["dcc_v1"] = dcc
        improvement = 100.0 * (
            baseline["max_root_error"] - dcc["max_root_error"]
        ) / max(baseline["max_root_error"], 1e-9)
        comparison = {
            "baseline": baseline,
            "dcc_v1": dcc,
            "peak_error_improvement_percent": improvement,
            "target_20mm_pass": bool(dcc["max_root_error"] < 0.020),
        }
        report_path = os.path.join(PROJECT_DIR, "grasp_workbench_ab.json")
        with open(report_path, "w", encoding="utf-8") as stream:
            json.dump(comparison, stream, indent=2)
        verdict = "PASS" if comparison["target_20mm_pass"] else "MISS"
        self._phase.text = (
            "Visual A/B complete: %s\n"
            "Baseline %.1f mm  ->  DCC v1 %.1f mm\n"
            "Peak-error improvement %.1f%% / target <20 mm"
            % (verdict, 1000.0 * baseline["max_root_error"],
               1000.0 * dcc["max_root_error"], improvement)
        )
        self._set_status(
            "A/B %s: baseline %.1f mm, DCC v1 %.1f mm; final DCC view paused"
            % (verdict, 1000.0 * baseline["max_root_error"],
               1000.0 * dcc["max_root_error"]))
        return comparison

    async def _run_allocator_ab(self):
        self._ab_results = {}
        self._phase.text = "Allocator A/B 1 of 2: running DCC v1"
        dcc = await self._run_sequence("dcc_v1")
        if dcc is None:
            return None
        self._ab_results["dcc_v1"] = dcc
        self._set_status(
            "DCC v1 complete: peak %.1f mm, hard-limit %d; preparing allocator..."
            % (1000.0 * dcc["max_root_error"], dcc["motor_saturation_frames"]))
        for _ in range(120):
            await omni.kit.app.get_app().next_update_async()

        self._phase.text = "Allocator A/B 2 of 2: running CoM Allocator v1"
        allocator = await self._run_sequence("com_allocator_v1")
        if allocator is None:
            return None
        self._ab_results["com_allocator_v1"] = allocator
        comparison = {
            "dcc_v1": dcc,
            "com_allocator_v1": allocator,
            "hard_limit_reduction_percent": 100.0 * (
                dcc["motor_saturation_frames"] - allocator["motor_saturation_frames"]
            ) / max(dcc["motor_saturation_frames"], 1),
            "position_target_20mm_pass": bool(allocator["max_root_error"] < 0.020),
            "grasp_pass": bool(allocator["success"]),
        }
        report_path = os.path.join(PROJECT_DIR, "grasp_workbench_allocator_ab.json")
        with open(report_path, "w", encoding="utf-8") as stream:
            json.dump(comparison, stream, indent=2)
        passed = (comparison["position_target_20mm_pass"]
                  and comparison["grasp_pass"]
                  and allocator["motor_saturation_frames"]
                  < dcc["motor_saturation_frames"])
        verdict = "PASS" if passed else "MISS"
        self._phase.text = (
            "Allocator A/B complete: %s\n"
            "DCC %.1f mm / %d hard-limit frames\n"
            "Allocator %.1f mm / %d hard-limit frames / reserve %d"
            % (verdict, 1000.0 * dcc["max_root_error"],
               dcc["motor_saturation_frames"],
               1000.0 * allocator["max_root_error"],
               allocator["motor_saturation_frames"],
               allocator["motor_reserve_frames"])
        )
        self._set_status(
            "Allocator A/B %s; final allocator grasp view paused" % verdict)
        return comparison

    def _on_checkpoint(self, text):
        self._checkpoint_waiting = True
        self._continue_button.enabled = True
        self._pause_button.enabled = False
        self._phase.text = text
        if self._auto_test:
            print("[WORKBENCH_AUTO_TEST] " + text, flush=True)
            self._continue_checkpoint()

    def _continue_checkpoint(self):
        if self._controller is None:
            return
        self._checkpoint_waiting = False
        self._continue_button.enabled = False
        self._pause_button.enabled = True
        self._controller.resume()

    def _toggle_pause(self):
        if self._controller is None or not self._controller.running:
            return
        if self._manual_paused:
            self._controller.resume()
            self._manual_paused = False
            self._pause_button.text = "Pause"
        else:
            self._controller.pause()
            self._manual_paused = True
            self._pause_button.text = "Resume"

    async def _automatic_acceptance(self):
        print("[WORKBENCH_AUTO_TEST] begin", flush=True)
        # Extension startup occurs before Kit finishes opening its initial stage.
        # Let the app-ready/render pipeline settle before replacing that stage.
        for _ in range(300):
            await omni.kit.app.get_app().next_update_async()
        if self._auto_run == "dcc":
            result = await self._run_sequence("dcc_v1")
        elif self._auto_run == "allocator":
            result = await self._run_sequence("com_allocator_v1")
        elif self._auto_run == "allocator_ab":
            result = await self._run_allocator_ab()
        elif self._auto_run == "baseline":
            result = await self._run_sequence("baseline")
        else:
            result = await self._run_ab()
        print("[WORKBENCH_AUTO_TEST] A/B result=%r" % result, flush=True)

    @staticmethod
    def _asset_view():
        ViewportManager.set_camera_view(
            "/OmniverseKit_Persp",
            eye=[1.35, -1.35, 0.15],
            target=[0.0, 0.0, -0.28],
        )

    @staticmethod
    def _run_view():
        ViewportManager.set_camera_view(
            "/OmniverseKit_Persp",
            eye=[2.25, -2.25, 1.25],
            target=[0.15, 0.0, 0.70],
        )

    @staticmethod
    def _bottom_view():
        ViewportManager.set_camera_view(
            "/OmniverseKit_Persp",
            eye=[0.75, -0.80, 0.92],
            target=[0.0, 0.0, 0.58],
        )

    @staticmethod
    def _top_view():
        ViewportManager.set_camera_view(
            "/OmniverseKit_Persp",
            eye=[0.0, 0.0, 3.2],
            target=[0.0, 0.0, 0.65],
        )
