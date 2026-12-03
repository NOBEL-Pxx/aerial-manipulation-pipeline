# -*- coding: utf-8 -*-
"""Replaceable leader/follower interfaces for aerial-manipulator teleoperation.

This module intentionally has no Isaac Sim imports.  It can be imported by
small unit tests and by future bridge/collector processes without starting Kit.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
import time
from typing import Callable, Optional, Sequence

import numpy as np


JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)


@dataclass(frozen=True)
class LeaderSample:
    q: np.ndarray
    timestamp: float
    sequence: int = 0

    def __post_init__(self) -> None:
        q = np.asarray(self.q, dtype=np.float64)
        if q.shape != (6,):
            raise ValueError(f"leader sample must have shape (6,), got {q.shape}")
        if not np.all(np.isfinite(q)):
            raise ValueError("leader sample contains NaN/Inf")
        object.__setattr__(self, "q", q)


class LeaderSource(ABC):
    """Every read returns five arm angles + normalized opening g, and timestamp."""

    @abstractmethod
    def read(self, now: Optional[float] = None) -> LeaderSample:
        raise NotImplementedError

    def close(self) -> None:
        pass


class SimLeaderSource(LeaderSource):
    """Leader source driven by the second simulated SO-101.

    ``publish`` is called once per physics frame after the GUI target has been
    written.  Keeping the timestamp frame-driven means a stationary human
    command remains fresh; timeout detects a stalled producer, not a still arm.
    """

    def __init__(self, initial_q: Sequence[float]) -> None:
        self._q = np.asarray(initial_q, dtype=np.float64).copy()
        if self._q.shape != (6,):
            raise ValueError("initial_q must contain six values")
        self._timestamp = time.monotonic()
        self._sequence = 0

    def publish(self, q: Sequence[float], timestamp: Optional[float] = None) -> None:
        q_array = np.asarray(q, dtype=np.float64)
        if q_array.shape != (6,) or not np.all(np.isfinite(q_array)):
            raise ValueError("sim leader publish requires six finite joint angles")
        self._q = q_array.copy()
        self._timestamp = time.monotonic() if timestamp is None else float(timestamp)
        self._sequence += 1

    def read(self, now: Optional[float] = None) -> LeaderSample:
        return LeaderSample(self._q.copy(), self._timestamp, self._sequence)


class ReplayLeaderSource(LeaderSource):
    """Deterministic trajectory source used for regression and acceptance tests."""

    def __init__(
        self,
        trajectory: Callable[[float], Sequence[float]],
        start_time: float = 0.0,
    ) -> None:
        self._trajectory = trajectory
        self._start_time = float(start_time)
        self._sequence = 0

    def read_at(self, elapsed: float, timestamp: Optional[float] = None) -> LeaderSample:
        self._sequence += 1
        stamp = time.monotonic() if timestamp is None else float(timestamp)
        return LeaderSample(np.asarray(self._trajectory(float(elapsed))), stamp, self._sequence)

    def read(self, now: Optional[float] = None) -> LeaderSample:
        current = time.monotonic() if now is None else float(now)
        return self.read_at(current - self._start_time, current)


class SerialLeaderUnavailable(RuntimeError):
    pass


class SerialLeaderSource(LeaderSource):
    """Thin LeRobot SO-101 leader adapter.

    The LeRobot API has changed package paths across releases, so imports stay
    lazy and failures are converted to one actionable error.  M1 catches this
    error and falls back to :class:`SimLeaderSource`.
    """

    def __init__(self, port: Optional[str] = None, robot_id: str = "so101_leader") -> None:
        try:
            from serial.tools import list_ports
        except Exception as exc:  # pragma: no cover - depends on optional hardware stack
            raise SerialLeaderUnavailable("pyserial 未安装，无法枚举 SO-101 串口") from exc

        ports = [entry.device for entry in list_ports.comports()]
        selected = port or (ports[0] if ports else None)
        if selected is None:
            raise SerialLeaderUnavailable("未检测到串口设备；已回退到 SimLeaderSource")

        try:  # LeRobot 0.4+
            from lerobot.teleoperators.so_leader.config_so_leader import SO101LeaderConfig
            from lerobot.teleoperators.so_leader.so_leader import SO101Leader

            config = SO101LeaderConfig(port=selected, id=robot_id)
            self._leader = SO101Leader(config)
            self._leader.connect()
        except Exception as exc:  # pragma: no cover - requires real device
            raise SerialLeaderUnavailable(
                f"检测到串口 {selected}，但 SO101Leader 初始化失败: {exc}；已回退到 SimLeaderSource"
            ) from exc

        self._sequence = 0

    def read(self, now: Optional[float] = None) -> LeaderSample:  # pragma: no cover - hardware only
        observation = self._leader.get_action()
        if isinstance(observation, dict):
            values = [float(observation[name]) for name in JOINT_NAMES]
        else:
            values = np.asarray(observation, dtype=np.float64).reshape(-1)[:6]
        self._sequence += 1
        return LeaderSample(np.asarray(values), time.monotonic() if now is None else now, self._sequence)

    def close(self) -> None:  # pragma: no cover - hardware only
        if hasattr(self, "_leader"):
            self._leader.disconnect()


class FollowerSink(ABC):
    @abstractmethod
    def write(self, sample: LeaderSample, now: float):
        raise NotImplementedError


@dataclass(frozen=True)
class FollowerStatus:
    target: np.ndarray
    clamped: bool
    slew_limited: bool
    timed_out: bool
    age_s: float


class SimFollowerSink(FollowerSink):
    """Clamp, slew-limit, timeout-protect, then command an Isaac articulation."""

    def __init__(
        self,
        command_fn: Callable[[np.ndarray], None],
        lower_limits: Sequence[float],
        upper_limits: Sequence[float],
        initial_target: Sequence[float],
        sign_map: Sequence[float] = (1, 1, 1, 1, 1, 1),
        offset: Sequence[float] = (0, 0, 0, 0, 0, 0),
        max_delta_per_frame: float = 0.02,
        timeout_s: float = 0.100,
        velocity_command_fn: Optional[Callable[[np.ndarray], None]] = None,
        sample_period_s: float = 1.0 / 60.0,
        gripper_channel=None,
    ) -> None:
        self._command_fn = command_fn
        self.gripper_channel = gripper_channel
        self._velocity_command_fn = velocity_command_fn
        self.lower = np.asarray(lower_limits, dtype=np.float64)
        self.upper = np.asarray(upper_limits, dtype=np.float64)
        self.sign = np.asarray(sign_map, dtype=np.float64)
        self.offset = np.asarray(offset, dtype=np.float64)
        self.last_target = np.asarray(initial_target, dtype=np.float64).copy()
        for name, value in (
            ("lower_limits", self.lower),
            ("upper_limits", self.upper),
            ("sign_map", self.sign),
            ("offset", self.offset),
            ("initial_target", self.last_target),
        ):
            if value.shape != (6,):
                raise ValueError(f"{name} must contain six values")
        self.max_delta = float(max_delta_per_frame)
        self.timeout_s = float(timeout_s)
        self.sample_period_s = float(sample_period_s)

    def write(self, sample: LeaderSample, now: float) -> FollowerStatus:
        age = max(0.0, float(now) - float(sample.timestamp))
        timed_out = age > self.timeout_s
        clamped = False
        slew_limited = False
        target = self.last_target.copy()
        target_velocity = np.zeros(6, dtype=np.float64)
        if not timed_out:
            requested = self.sign * sample.q + self.offset
            if self.gripper_channel is not None:
                requested[5] = self.gripper_channel.angle(sample.q[5])
            bounded = np.clip(requested, self.lower, self.upper)
            clamped = not np.allclose(requested, bounded, atol=1.0e-10)
            delta = bounded - self.last_target
            limited_delta = np.clip(delta, -self.max_delta, self.max_delta)
            slew_limited = not np.allclose(delta, limited_delta, atol=1.0e-10)
            target = self.last_target + limited_delta
            target_velocity = limited_delta / self.sample_period_s
            self.last_target = target.copy()
        self._command_fn(target)
        if self._velocity_command_fn is not None:
            self._velocity_command_fn(target_velocity)
        return FollowerStatus(target, clamped, slew_limited, timed_out, age)


class RealFollowerSink(FollowerSink):
    """Reserved extension point; no real follower is authorized in M1."""

    def write(self, sample: LeaderSample, now: float):
        raise NotImplementedError("RealFollowerSink is reserved for a future milestone")


def m1_replay_trajectory(home: Sequence[float], elapsed_s: float) -> np.ndarray:
    """M1 acceptance trajectory: static, single-joint sine, then smooth multisine."""

    home_q = np.asarray(home, dtype=np.float64)
    q = home_q.copy()
    t = float(elapsed_s)
    if t < 5.0:
        return q
    if t < 20.0:
        q[0] += 0.5 * math.sin(2.0 * math.pi * 0.2 * (t - 5.0))
        return q
    u = t - 20.0
    amplitudes = np.asarray((0.32, 0.25, 0.24, 0.20, 0.20, 0.32))
    frequencies = np.asarray((0.11, 0.09, 0.13, 0.15, 0.08, 0.07))
    phases = np.asarray((0.0, 0.8, 1.6, 2.4, 3.2, 4.0))
    return q + amplitudes * np.sin(2.0 * math.pi * frequencies * u + phases)

