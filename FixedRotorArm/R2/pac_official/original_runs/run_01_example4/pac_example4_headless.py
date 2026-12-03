"""Run PAC Example 4 with the original script, using a headless viewer shim.

The shim replaces only mujoco.viewer.launch_passive, which is a visualization
window. No controller parameter, model, task, reference, or control-loop logic
is changed.
"""
import sys
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "source"
sys.path.insert(0, str(SOURCE))

import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402,F401


class _HeadlessViewer:
    def __init__(self):
        self.opt = mujoco.MjvOption()
        self.user_scn = None
        self.cam = mujoco.MjvCamera()

    def sync(self):
        return None

    def is_running(self):
        return False

    def close(self):
        return None


def _launch_passive(*args, **kwargs):
    return _HeadlessViewer()


mujoco.viewer.launch_passive = _launch_passive

import pac_standalone  # noqa: E402

pac_standalone.example_fiberthex_interaction()
