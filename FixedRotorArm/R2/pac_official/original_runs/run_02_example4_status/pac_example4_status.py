"""Second original PAC Example 4 run, adding read-only solver-status capture.

The control computation is the original method. The wrapper only reads
AcadosSolver.get_status() after the original compute_control returns.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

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

_statuses = []
_orig_compute_control = pac_standalone.NMPCController.compute_control


def _wrapped_compute_control(self, *args, **kwargs):
    control = _orig_compute_control(self, *args, **kwargs)
    _statuses.append(int(self.solver.get_status()))
    return control


pac_standalone.NMPCController.compute_control = _wrapped_compute_control

pac_standalone.example_fiberthex_interaction()

statuses = np.asarray(_statuses, dtype=np.int64)
np.savez_compressed("solver_status.npz", status=statuses)
unique, counts = np.unique(statuses, return_counts=True)
summary = {
    "calls": int(statuses.size),
    "status_counts": {int(k): int(v) for k, v in zip(unique, counts)},
    "all_success_0_2_5": bool(np.all(np.isin(statuses, [0, 2, 5]))),
}
with open("solver_status_summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, indent=2)
print(json.dumps(summary, indent=2))
