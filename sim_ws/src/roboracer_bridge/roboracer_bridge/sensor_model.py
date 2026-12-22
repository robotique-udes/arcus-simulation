"""Sensor imperfections and latency for the RoboRacer bridge.

The simulator hands the bridge exact state: the true pose, velocities and
accelerations. A real car never sees that. This module degrades it the way
the car's own sensors would, so localization and control are tested against
realistic inputs:

* :class:`OdomDriftModel` dead-reckons a planar pose from noisy, mis-scaled
  wheel speed and a biased yaw rate, like VESC wheel odometry. Its pose drifts
  away from the truth over time; height, roll and pitch stay true.
* :class:`ImuNoiseModel` adds white noise and a constant per-run bias to the
  gyro and accelerometer, and lets the reported heading drift with the gyro
  bias.
* :class:`DelayLine` runs callbacks a fixed time after they are scheduled, in
  order, on its own thread: command and sensor latency.

Only the standard library and NumPy are used, so it is testable without ROS.
"""

from __future__ import annotations

import heapq
import itertools
import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np

# A single-frame jump of the true pose larger than this (metres) is a teleport
# (reset, placement, restart), not motion: drifting estimates re-sync to it.
TELEPORT_DISTANCE = 0.5
# Below this true speed (m/s) the wheels are treated as stopped.
STANDSTILL_SPEED = 0.02


def yaw_quat_xyzw(yaw: float) -> tuple[float, float, float, float]:
    """Quaternion ``(x, y, z, w)`` for a rotation of ``yaw`` about +Z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_multiply_xyzw(
    a: tuple[float, float, float, float], b: tuple[float, float, float, float]
) -> tuple[float, float, float, float]:
    """Hamilton product ``a * b`` of two ``(x, y, z, w)`` quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def wrap_angle(angle: float) -> float:
    """Wrap an angle to ``[-pi, pi)``."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class OdomNoiseConfig:
    """Wheel-odometry error model. All zeros gives exact odometry."""

    linear_noise_std: float = 0.05  # m/s, white noise on body-frame speed
    speed_scale_error: float = 0.03  # fraction; +0.03 reads 3 % fast (wheel radius error)
    yaw_rate_noise_std: float = 0.02  # rad/s, white noise on yaw rate
    yaw_rate_bias: float = 0.005  # rad/s, constant yaw-rate error (heading drift)


@dataclass(frozen=True)
class ImuNoiseConfig:
    """IMU error model. All zeros gives an exact IMU."""

    gyro_noise_std: float = 0.005  # rad/s, white noise per axis
    gyro_bias_std: float = 0.002  # rad/s, std of the constant per-run bias per axis
    accel_noise_std: float = 0.05  # m/s^2, white noise per axis
    accel_bias_std: float = 0.05  # m/s^2, std of the constant per-run bias per axis
    orientation_noise_std: float = 0.002  # rad, white noise on the reported heading


@dataclass
class OdomEstimate:
    """One odometry output: the drifting pose and the measured body twist."""

    position: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    linear_velocity: tuple[float, float, float]
    angular_velocity: tuple[float, float, float]
    pose_covariance: list[float]  # 6x6 row-major (x, y, z, roll, pitch, yaw)
    twist_covariance: list[float]


@dataclass
class ImuEstimate:
    """One IMU output with its covariances (3x3 row-major)."""

    orientation_xyzw: tuple[float, float, float, float]
    angular_velocity: tuple[float, float, float]
    linear_acceleration: tuple[float, float, float]
    orientation_covariance: list[float]
    angular_velocity_covariance: list[float]
    linear_acceleration_covariance: list[float]


def _diag6(values: tuple[float, ...]) -> list[float]:
    cov = [0.0] * 36
    for i, v in enumerate(values):
        cov[i * 7] = float(v)
    return cov


def _diag3(value: float) -> list[float]:
    return [value, 0.0, 0.0, 0.0, value, 0.0, 0.0, 0.0, value]


class OdomDriftModel:
    """Dead-reckoned planar odometry from noisy measurements of the true motion.

    ``update`` takes the true pose and body velocities of one frame and returns
    the odometry a real car would report. The planar pose (x, y, yaw) is
    integrated from the measured speed and yaw rate, so its error grows with
    distance driven. It starts at, and re-syncs to, the true pose on the first
    frame and after any teleport (reset or placement).
    """

    def __init__(self, config: OdomNoiseConfig, rng: np.random.Generator) -> None:
        self.config = config
        self.rng = rng
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._var_xy = 0.0
        self._var_yaw = 0.0
        self._last_true_xy: tuple[float, float] | None = None
        self._last_time: float | None = None

    def _resync(self, x: float, y: float, yaw: float) -> None:
        self._x, self._y, self._yaw = x, y, yaw
        self._var_xy = 0.0
        self._var_yaw = 0.0

    def update(
        self,
        sim_time: float,
        position: Any,
        orientation_xyzw: tuple[float, float, float, float],
        linear_velocity_body: Any,
        angular_velocity_body: Any,
    ) -> OdomEstimate:
        cfg = self.config
        px, py, pz = (float(v) for v in position)
        qx, qy, qz, qw = orientation_xyzw
        true_yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

        dt = 0.0 if self._last_time is None else sim_time - self._last_time
        teleported = (
            self._last_true_xy is None
            or dt <= 0.0  # time went backwards or stood still: a restart
            or math.hypot(px - self._last_true_xy[0], py - self._last_true_xy[1])
            > TELEPORT_DISTANCE
        )
        self._last_true_xy = (px, py)
        self._last_time = sim_time

        vx, vy, vz = (float(v) for v in linear_velocity_body)
        wx, wy, wz = (float(v) for v in angular_velocity_body)
        scale = 1.0 + cfg.speed_scale_error
        vx_m = vx * scale
        vy_m = vy * scale
        if cfg.linear_noise_std > 0:
            vx_m += self.rng.normal(0.0, cfg.linear_noise_std)
            vy_m += self.rng.normal(0.0, cfg.linear_noise_std)
        wz_m = wz + cfg.yaw_rate_bias
        if cfg.yaw_rate_noise_std > 0:
            wz_m += self.rng.normal(0.0, cfg.yaw_rate_noise_std)
        if math.hypot(vx, vy) < STANDSTILL_SPEED:
            # Wheel odometry reads zero when the wheels are not turning.
            vx_m = vy_m = wz_m = 0.0

        if teleported:
            self._resync(px, py, true_yaw)
        else:
            # Midpoint integration of the measured planar motion.
            mid_yaw = self._yaw + 0.5 * wz_m * dt
            c, s = math.cos(mid_yaw), math.sin(mid_yaw)
            self._x += (vx_m * c - vy_m * s) * dt
            self._y += (vx_m * s + vy_m * c) * dt
            self._yaw = wrap_angle(self._yaw + wz_m * dt)
            self._var_xy += (cfg.linear_noise_std * dt) ** 2 + (cfg.speed_scale_error * math.hypot(vx, vy) * dt) ** 2
            self._var_yaw += (cfg.yaw_rate_noise_std * dt) ** 2 + (cfg.yaw_rate_bias * dt) ** 2

        # Keep the true height, roll and pitch; replace only the heading.
        yaw_error = wrap_angle(self._yaw - true_yaw)
        orientation = quat_multiply_xyzw(yaw_quat_xyzw(yaw_error), orientation_xyzw)

        lin_var = max(cfg.linear_noise_std**2, 1e-6)
        ang_var = max(cfg.yaw_rate_noise_std**2, 1e-6)
        small = 1e-6
        return OdomEstimate(
            position=(self._x, self._y, pz),
            orientation_xyzw=orientation,
            linear_velocity=(vx_m, vy_m, vz),
            angular_velocity=(wx, wy, wz_m),
            pose_covariance=_diag6(
                (self._var_xy + small, self._var_xy + small, small, small, small, self._var_yaw + small)
            ),
            twist_covariance=_diag6((lin_var, lin_var, small, small, small, ang_var)),
        )


class ImuNoiseModel:
    """White noise plus a constant per-run bias on the gyro and accelerometer.

    The reported orientation keeps the true roll and pitch (gravity keeps
    those observable) but its heading drifts with the gyro's z bias, as an
    IMU's integrated yaw does. The drift resets on a teleport.
    """

    def __init__(self, config: ImuNoiseConfig, rng: np.random.Generator) -> None:
        self.config = config
        self.rng = rng
        self.gyro_bias = rng.normal(0.0, config.gyro_bias_std, 3) if config.gyro_bias_std > 0 else np.zeros(3)
        self.accel_bias = (
            rng.normal(0.0, config.accel_bias_std, 3) if config.accel_bias_std > 0 else np.zeros(3)
        )
        self._yaw_drift = 0.0
        self._last_time: float | None = None
        self._last_true_xy: tuple[float, float] | None = None

    def _noise(self, std: float) -> np.ndarray:
        return self.rng.normal(0.0, std, 3) if std > 0 else np.zeros(3)

    def update(
        self,
        sim_time: float,
        position: Any,
        orientation_xyzw: tuple[float, float, float, float],
        angular_velocity_body: Any,
        linear_acceleration_body: Any,
    ) -> ImuEstimate:
        cfg = self.config
        px, py = float(position[0]), float(position[1])
        dt = 0.0 if self._last_time is None else sim_time - self._last_time
        if (
            self._last_true_xy is None
            or dt <= 0.0
            or math.hypot(px - self._last_true_xy[0], py - self._last_true_xy[1]) > TELEPORT_DISTANCE
        ):
            self._yaw_drift = 0.0
        else:
            self._yaw_drift = wrap_angle(self._yaw_drift + float(self.gyro_bias[2]) * dt)
        self._last_time = sim_time
        self._last_true_xy = (px, py)

        gyro = np.asarray(angular_velocity_body, dtype=np.float64) + self.gyro_bias + self._noise(cfg.gyro_noise_std)
        accel = (
            np.asarray(linear_acceleration_body, dtype=np.float64)
            + self.accel_bias
            + self._noise(cfg.accel_noise_std)
        )
        heading_error = self._yaw_drift
        if cfg.orientation_noise_std > 0:
            heading_error += float(self.rng.normal(0.0, cfg.orientation_noise_std))
        orientation = quat_multiply_xyzw(yaw_quat_xyzw(heading_error), orientation_xyzw)

        return ImuEstimate(
            orientation_xyzw=orientation,
            angular_velocity=tuple(float(v) for v in gyro),
            linear_acceleration=tuple(float(v) for v in accel),
            orientation_covariance=_diag3(max(cfg.orientation_noise_std**2, 1e-6)),
            angular_velocity_covariance=_diag3(max(cfg.gyro_noise_std**2, 1e-6)),
            linear_acceleration_covariance=_diag3(max(cfg.accel_noise_std**2, 1e-6)),
        )


class DelayLine:
    """Runs callbacks ``delay`` seconds after they are scheduled, in FIFO order.

    One worker thread sleeps until the earliest callback is due. With
    ``delay <= 0`` callbacks run immediately on the caller's thread, so a
    disabled delay adds no overhead or thread hops.
    """

    def __init__(self, delay: float, name: str) -> None:
        self.delay = max(0.0, float(delay))
        self._heap: list[tuple[float, int, Callable[[], None]]] = []
        self._counter = itertools.count()
        self._cond = threading.Condition()
        self._stopped = False
        self._thread: threading.Thread | None = None
        self.on_error: Callable[[Exception], None] | None = None
        if self.delay > 0.0:
            self._thread = threading.Thread(target=self._run, name=name, daemon=True)
            self._thread.start()

    def schedule(self, callback: Callable[[], None]) -> None:
        if self.delay <= 0.0:
            callback()
            return
        due = time.monotonic() + self.delay
        with self._cond:
            heapq.heappush(self._heap, (due, next(self._counter), callback))
            self._cond.notify()

    def stop(self) -> None:
        with self._cond:
            self._stopped = True
            self._heap.clear()
            self._cond.notify()

    def _run(self) -> None:
        while True:
            with self._cond:
                while not self._stopped and (
                    not self._heap or self._heap[0][0] > time.monotonic()
                ):
                    timeout = None if not self._heap else self._heap[0][0] - time.monotonic()
                    self._cond.wait(timeout)
                if self._stopped:
                    return
                _, _, callback = heapq.heappop(self._heap)
            try:
                callback()
            except Exception as exc:  # keep the line alive; report through the owner
                if self.on_error is not None:
                    self.on_error(exc)
