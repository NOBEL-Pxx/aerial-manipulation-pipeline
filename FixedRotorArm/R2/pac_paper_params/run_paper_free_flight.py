#!/usr/bin/env python3
"""PAC paper-parameter free-flight 4 N pulse reconstruction.

This is NOT the paper's MATLAB-Simulink/MATMPC code and NOT a claim of
PAPER_EXPERIMENT_REPRODUCED.  It reuses the author-maintained standalone PAC
implementation, changes only the parameter set / control rate / external-force
harness, and logs every assumption.
"""

from __future__ import annotations

import hashlib
import json
import os
import sys
import time
from datetime import datetime

sys.path.insert(0, "/root/r2/pac")

import numpy as np
import mujoco

from pac_standalone import (
    ControllerConfig,
    ExperimentLogger,
    FiberthexWallScene,
    HexarotorConfig,
    HexarotorDynamics,
    MuJoCoInterface,
    NMPCController,
    SimulationConfig,
    constant_reference,
    quat2rot_numpy,
)


PAPER_COMMIT = "0794c77f0799fb21c70391e8d89a868598b4495b"
PAC_PY = "/root/r2/pac/pac_standalone.py"


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class PaperRateNMPCController(NMPCController):
    """The author code hard-codes an impedance update every 10 control steps.

    At 250 Hz control and 0.1 s NMPC dt the correct interval is 25 steps.
    This is a control-rate parameterisation fix, not a change to the PAC law.
    """

    def __init__(self, *args, impedance_update_every: int = 25, **kwargs):
        super().__init__(*args, **kwargs)
        self.impedance_update_every = int(impedance_update_every)
        self.solver_statuses: list[int] = []

    def get_impedance_state(self):
        if self.counter == self.impedance_update_every:
            predicted_state = self.solver.get(1, "x")
            impedance_position = predicted_state[19:22]
            impedance_velocity = predicted_state[22:25]
            self.counter = 1
            return impedance_position, impedance_velocity
        self.counter += 1
        return self.impedance_position, self.impedance_velocity

    def compute_control(self, *args, **kwargs):
        control = super().compute_control(*args, **kwargs)
        self.solver_statuses.append(int(self.solver.get_status()))
        return control


class PaperFreeFlightInterface(MuJoCoInterface):
    """MuJoCo harness for the paper's simulated 4 N pulse at the end-effector.

    The force is applied physically at the end-effector (force + equivalent
    torque at the body origin) and also injected as the measured external
    force that the PAC controller receives.  This emulates the paper's
    simulation, where the pulse is known/measured, not a hidden disturbance.
    """

    PULSE_START_S = 5.0
    PULSE_END_S = 20.0
    PULSE_FORCE_N = np.array([-4.0, 0.0, 0.0])
    DEADBAND_N = 0.2

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._post_init_time = 0.0
        # The author XML is the 2.0 kg Fiberthex.  The paper simulation uses a
        # 2.8 kg vehicle with [0.115, 0.114, 0.194] inertia.  Set the physical
        # MuJoCo body properties, not only the controller model.
        self.model.body_mass[self.body_id] = 2.8
        self.model.body_inertia[self.body_id] = np.array([0.115, 0.114, 0.194])
        mujoco.mj_setConst(self.model, self.data)

    def initialize_hover(self):
        super().initialize_hover()
        self._post_init_time = float(self.data.time)

    def pulse_active(self) -> bool:
        t = float(self.data.time) - self._post_init_time
        return self.PULSE_START_S <= t < self.PULSE_END_S

    def get_contact_forces_from_sensor(self) -> np.ndarray:
        # Free flight: the only external force is the known pulse.  The
        # author's Butterworth filter is retained by the parent call; the
        # paper's 0.2 N deadband is applied afterwards.
        measured = super().get_contact_forces_from_sensor()
        if self.pulse_active():
            measured = self.PULSE_FORCE_N.copy()
        measured = np.where(np.abs(measured) < self.DEADBAND_N, 0.0, measured)
        return measured

    def apply_control_to_mujoco(self, control: np.ndarray, state: np.ndarray):
        wrench = super().apply_control_to_mujoco(control, state)
        self.data.xfrc_applied[:, :] = 0.0
        if self.pulse_active():
            quat = self.data.qpos[3:7].copy()
            r_ee_world = quat2rot_numpy(quat) @ self.robot_config.ee_offset
            self.data.xfrc_applied[self.body_id, 0:3] = self.PULSE_FORCE_N
            self.data.xfrc_applied[self.body_id, 3:6] = np.cross(
                r_ee_world, self.PULSE_FORCE_N
            )
        return wrench


def main() -> None:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    duration = float(os.environ.get("PAC_DURATION", "30.0"))
    control_weight = float(os.environ.get("PAC_CTRL_WEIGHT", "1e-4"))
    run_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "runs", f"free_flight_{stamp}")
    os.makedirs(run_dir, exist_ok=True)
    os.chdir(run_dir)

    robot = HexarotorConfig(
        mass=2.8,
        arm_length=0.35,          # derived: rotor-to-rotor 0.7 m -> arm length 0.35 m
        alpha_tilt=20.0,
        beta_tilt=0.0,
        Jxx=0.115,
        Jyy=0.114,
        Jzz=0.194,
        c_f=11.75e-4,
        c_t=2.388e-5,
        w_min=16.0,               # UNSPECIFIED in paper; author repo value
        w_max=110.0,              # UNSPECIFIED in paper; author repo value
    )

    ctrl = ControllerConfig(
        dt=0.1,
        horizon=15,
        M=np.array([2.8, 2.8, 2.8]),
        D=np.array([11.2, 11.2, 11.2]),
        K=np.array([11.2, 11.2, 11.2]),
        position_weight=np.array([50.0, 50.0, 50.0]),
        quaternion_weight=5e5,
        velocity_weight=np.array([50.0, 50.0, 50.0]),
        angular_velocity_weight=np.array([1.0, 1.0, 1.0]),
        control_weight=control_weight,
        df_min=-20.0,
        df_max=20.0,
        gen_build_code=True,
    )

    sim = SimulationConfig(
        dt=0.001,
        dt_control=0.004,
        decimation=4,
        num_steps=int(duration * 1000),
        render_video=False,
        log_directory="logs",
    )

    ref = constant_reference(
        position=np.array([0.695, 0.0, 1.0]),
        # The author XML starts at 30 deg yaw; use the same trim yaw so the
        # free-flight experiment measures the force response, not a yaw slew.
        quaternion=np.array([np.cos(np.deg2rad(15.0)), 0.0, 0.0, np.sin(np.deg2rad(15.0))]),
        velocity=np.zeros(3),
        angular_velocity=np.zeros(3),
    )

    print("Building paper-parameter PAC...")
    dynamics = HexarotorDynamics(robot)
    controller = PaperRateNMPCController(
        dynamics, ctrl, robot, impedance_update_every=25
    )
    interface = PaperFreeFlightInterface(FiberthexWallScene, controller, robot, sim)

    metadata = {
        "classification": "PARTIAL_PAPER_PARAMETER_RECONSTRUCTION",
        "official_repo_commit": PAPER_COMMIT,
        "pac_standalone_sha256": sha256(PAC_PY),
        "paper": "Alharbat et al., Predictive Admittance Control for Aerial Physical Interaction, IEEE RA-L 2025",
        "experiment": "free-flight 4 N pulse along -x_W, 5 s to 20 s, 30 s total",
        "hover_reference": "end-effector [0.695, 0, 1.0] m, chosen as the model's initial EE position; only the displacement response is compared",
        "parameter_status": {
            "mass": "EXPLICIT_IN_PAPER: 2.8 kg",
            "inertia": "EXPLICIT_IN_PAPER: [0.115, 0.114, 0.194]",
            "thrust_coefficient": "EXPLICIT_IN_PAPER: 11.75e-4 N/Hz^2",
            "torque_drag_coefficient": "EXPLICIT_IN_PAPER: 2.388e-5 Nm/Hz^2",
            "rotor_tilt": "EXPLICIT_IN_PAPER: +/-20 deg",
            "rotor_to_rotor_distance": "EXPLICIT_IN_PAPER: 0.7 m; arm_length=0.35 derived",
            "control_rate": "EXPLICIT_IN_PAPER: 250 Hz; dt_control=0.004 s",
            "nmpc_horizon": "EXPLICIT_IN_PAPER: N=15, dt=0.1 s, tf=1.5 s",
            "weights": "EXPLICIT_IN_TABLE_II: Qp=50, Qdp=50, Qddp=0, Qq=5e5, Qomega=1, Qdomega=0, no input penalty",
            "input_penalty": "PAPER: no explicit input penalty; NUMERICAL_REGULARIZATION: control_weight=1e-6 to keep the acados QP Hessian nonsingular",
            "impedance": "EXPLICIT_IN_PAPER: M=2.8I, D=11.2I, K=11.2I",
            "force_deadband": "EXPLICIT_IN_PAPER: 0.2 N; implemented after the author Butterworth filter",
            "actuator_thrust_limits": "UNSPECIFIED in paper; author repo w_min=16, w_max=110 used",
            "thrust_rate_limits": "DERIVED_FROM_FIGURE_6: visible +/-20 N/s dashed bounds; code uses -20/+20",
            "end_effector_offset": "UNSPECIFIED in paper; author repo [0.6019, -0.3475, 0] used",
            "com_offset": "UNSPECIFIED in paper; zero used",
            "solver": "author repo acados SQP_RTI + HPIPM, not paper MATMPC/qpOASES",
        },
        "harness_changes": [
            "impedance_update_every=25 instead of hard-coded 10 (control-rate parameterisation fix)",
            "external 4 N pulse applied at EE and injected as measured force",
            "0.2 N component-wise deadband applied after author Butterworth filter",
        ],
        "control_weight_used": control_weight,
        "run_started": stamp,
    }

    start = time.time()
    results = interface.run_control_loop(
        reference_fn=ref,
        duration=duration,
        render=False,
        realtime=False,
        verbose=True,
        video_filename=None,
    )
    elapsed = time.time() - start

    logger = ExperimentLogger(robot, ctrl, sim)
    logger.log_results(results, experiment_name="PAC_PAPER_FREE_FLIGHT", reference_trajectory=ref)
    interface.save_predictions_to_file(f"PAC_PAPER_FREE_FLIGHT_{stamp}.pkl")

    metadata.update({
        "run_dir": run_dir,
        "elapsed_s": elapsed,
        "control_calls": len(controller.solver_statuses),
        "solver_status_counts": {str(k): int(v) for k, v in zip(*np.unique(controller.solver_statuses, return_counts=True))} if controller.solver_statuses else {},
        "samples": int(len(results["times"])),
    })
    with open("run_metadata.json", "w", encoding="utf-8") as f:
        json.dump(metadata, f, indent=2, ensure_ascii=False)

    print(f"Saved run to {run_dir}")


if __name__ == "__main__":
    main()
