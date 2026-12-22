"""Unit tests for the bridge's sensor noise and latency models."""

from __future__ import annotations

import math
import threading
import time

import numpy as np

from roboracer_bridge.sensor_model import (
    DelayLine,
    ImuNoiseConfig,
    ImuNoiseModel,
    OdomDriftModel,
    OdomNoiseConfig,
    yaw_quat_xyzw,
)

DT = 0.02
EXACT_ODOM = OdomNoiseConfig(0.0, 0.0, 0.0, 0.0)
EXACT_IMU = ImuNoiseConfig(0.0, 0.0, 0.0, 0.0, 0.0)


def _yaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _circle(steps, speed=2.0, yaw_rate=0.5):
    """True states of a car driving a circle: (t, pos, quat, v_body, w_body)."""
    x = y = yaw = 0.0
    for i in range(steps):
        yield i * DT, (x, y, 0.1), yaw_quat_xyzw(yaw), (speed, 0.0, 0.0), (0.0, 0.0, yaw_rate)
        mid = yaw + 0.5 * yaw_rate * DT
        x += speed * math.cos(mid) * DT
        y += speed * math.sin(mid) * DT
        yaw += yaw_rate * DT


def test_exact_config_reproduces_truth():
    model = OdomDriftModel(EXACT_ODOM, np.random.default_rng(0))
    for t, pos, q, v, w in _circle(500):
        est = model.update(t, pos, q, v, w)
        assert math.hypot(est.position[0] - pos[0], est.position[1] - pos[1]) < 1e-6
        assert abs(math.remainder(_yaw(est.orientation_xyzw) - _yaw(q), 2 * math.pi)) < 1e-6
        assert est.position[2] == pos[2]


def test_default_noise_drifts_but_stays_plausible():
    model = OdomDriftModel(OdomNoiseConfig(), np.random.default_rng(0))
    for t, pos, q, v, w in _circle(1500):  # 30 s, 60 m driven
        est = model.update(t, pos, q, v, w)
    error = math.hypot(est.position[0] - pos[0], est.position[1] - pos[1])
    assert 0.05 < error < 10.0  # it drifts, but not absurdly
    assert est.pose_covariance[0] > 0.0  # uncertainty grows


def test_standstill_does_not_drift():
    model = OdomDriftModel(OdomNoiseConfig(), np.random.default_rng(0))
    q = yaw_quat_xyzw(0.3)
    for i in range(500):
        est = model.update(i * DT, (1.0, 2.0, 0.0), q, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert est.position[:2] == (1.0, 2.0)
    assert abs(_yaw(est.orientation_xyzw) - 0.3) < 1e-9


def test_teleport_resyncs_to_truth():
    model = OdomDriftModel(OdomNoiseConfig(yaw_rate_bias=0.2), np.random.default_rng(0))
    for t, pos, q, v, w in _circle(500):
        model.update(t, pos, q, v, w)
    est = model.update(500 * DT, (20.0, -5.0, 0.0), yaw_quat_xyzw(1.0), (0.0, 0.0, 0.0), (0, 0, 0))
    assert est.position[:2] == (20.0, -5.0)
    assert abs(_yaw(est.orientation_xyzw) - 1.0) < 1e-9


def test_imu_exact_and_biased():
    exact = ImuNoiseModel(EXACT_IMU, np.random.default_rng(0))
    est = exact.update(0.0, (0, 0, 0), yaw_quat_xyzw(0.2), (0.1, 0.2, 0.3), (1.0, 2.0, 9.8))
    assert est.angular_velocity == (0.1, 0.2, 0.3)
    assert est.linear_acceleration == (1.0, 2.0, 9.8)

    noisy = ImuNoiseModel(ImuNoiseConfig(), np.random.default_rng(1))
    gyro = np.array(
        [
            noisy.update(i * DT, (0, 0, 0), yaw_quat_xyzw(0.0), (0, 0, 0), (0, 0, 9.8)).angular_velocity
            for i in range(2000)
        ]
    )
    # The mean converges on the per-run bias; the spread is the white noise.
    assert np.allclose(gyro.mean(axis=0), noisy.gyro_bias, atol=0.001)
    assert np.allclose(gyro.std(axis=0), 0.005, rtol=0.15)


def test_delay_line_delays_in_order():
    line = DelayLine(0.05, "test-delay")
    got: list[tuple[int, float]] = []
    done = threading.Event()
    start = time.monotonic()
    for i in range(5):
        line.schedule(lambda i=i: (got.append((i, time.monotonic() - start)), i == 4 and done.set()))
    assert done.wait(1.0)
    line.stop()
    assert [i for i, _ in got] == [0, 1, 2, 3, 4]
    assert all(elapsed >= 0.05 for _, elapsed in got)


def test_zero_delay_runs_inline():
    line = DelayLine(0.0, "test-inline")
    got = []
    line.schedule(lambda: got.append(1))
    assert got == [1]
