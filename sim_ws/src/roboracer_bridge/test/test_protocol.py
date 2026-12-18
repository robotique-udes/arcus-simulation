"""Unit tests for roboracer_bridge protocol and math helpers."""

from __future__ import annotations

import json
import math
import socket

import numpy as np

from roboracer_bridge.protocol import (
    quat_wxyz_to_xyzw,
    quat_xyzw_to_yaw,
    recv_frame,
    send_command,
    send_frame,
    twist_to_ackermann,
    world_to_body_vec,
)


def test_frame_roundtrip_with_binary_buffers() -> None:
    s1, s2 = socket.socketpair()
    try:
        lidar = np.array([1.5, 2.5, 3.5], dtype=np.float32)
        rgb = np.arange(12, dtype=np.uint8).reshape(2, 2, 3)
        header = {"sim_time": 1.25, "step": 10}
        send_frame(s1, header, [lidar.tobytes(), rgb.tobytes()])

        rx_header, rx_payload = recv_frame(s2)
        assert rx_header["sim_time"] == 1.25
        assert rx_header["step"] == 10
        assert rx_header["payload_bytes"] == lidar.nbytes + rgb.nbytes

        rx_lidar = np.frombuffer(rx_payload, dtype=np.float32, count=3, offset=0)
        rx_rgb = np.frombuffer(rx_payload, dtype=np.uint8, count=12, offset=lidar.nbytes).reshape(
            2, 2, 3
        )
        np.testing.assert_allclose(rx_lidar, lidar)
        np.testing.assert_array_equal(rx_rgb, rgb)
    finally:
        s1.close()
        s2.close()


def test_send_command_roundtrip() -> None:
    s1, s2 = socket.socketpair()
    try:
        send_command(s1, {"type": "drive", "steering": 0.25, "speed": 3.0})
        data = s2.recv(1024).decode("utf-8").strip()
        assert json.loads(data) == {"type": "drive", "steering": 0.25, "speed": 3.0}
    finally:
        s1.close()
        s2.close()


def test_world_to_body_vec_yaw_90_deg() -> None:
    # +90 deg yaw around Z: world +Y is body +X
    half = math.pi / 4.0
    q_wxyz = (math.cos(half), 0.0, 0.0, math.sin(half))
    v_body = world_to_body_vec(q_wxyz, [0.0, 2.0, 0.0])
    np.testing.assert_allclose(v_body, [2.0, 0.0, 0.0], atol=1e-6)


def test_quaternion_conversions() -> None:
    yaw = 0.7
    half = yaw / 2.0
    q_wxyz = (math.cos(half), 0.0, 0.0, math.sin(half))
    qx, qy, qz, qw = quat_wxyz_to_xyzw(q_wxyz)
    assert math.isclose(quat_xyzw_to_yaw(qx, qy, qz, qw), yaw, rel_tol=1e-6)


def test_twist_to_ackermann() -> None:
    steer, speed = twist_to_ackermann(2.0, 0.0, 0.325)
    assert steer == 0.0
    assert speed == 2.0

    steer_left, speed_fwd = twist_to_ackermann(2.0, 1.0, 0.325)
    assert steer_left > 0.0
    assert speed_fwd == 2.0
