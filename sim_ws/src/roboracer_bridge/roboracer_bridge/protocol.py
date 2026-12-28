"""Standard library and NumPy only: imported by both sim_worker (uv Python 3.13) and bridge_node (ROS Python 3.12)."""

from __future__ import annotations

import json
import math
import socket
import struct
from typing import Any

import numpy as np

HEADER_STRUCT = struct.Struct("!I")


def send_frame(sock: socket.socket, header: dict[str, Any], buffers: list[bytes]) -> None:
    payload_bytes = sum(len(buf) for buf in buffers)
    envelope = dict(header)
    envelope["payload_bytes"] = payload_bytes
    header_bytes = json.dumps(envelope, separators=(",", ":")).encode("utf-8")
    chunks = [HEADER_STRUCT.pack(len(header_bytes)), header_bytes, *buffers]
    sock.sendall(b"".join(chunks))


def recv_exact(sock: socket.socket, size: int) -> bytes:
    if size == 0:
        return b""
    buf = bytearray(size)
    view = memoryview(buf)
    received = 0
    while received < size:
        n = sock.recv_into(view[received:], size - received)
        if n == 0:
            raise EOFError("Socket closed while reading frame")
        received += n
    return bytes(buf)


def recv_frame(sock: socket.socket) -> tuple[dict[str, Any], bytes]:
    (header_len,) = HEADER_STRUCT.unpack(recv_exact(sock, HEADER_STRUCT.size))
    header = json.loads(recv_exact(sock, header_len).decode("utf-8"))
    payload_len = int(header.get("payload_bytes", 0))
    payload = recv_exact(sock, payload_len)
    return header, payload


def send_command(sock: socket.socket, command: dict[str, Any]) -> None:
    data = (json.dumps(command, separators=(",", ":")) + "\n").encode("utf-8")
    sock.sendall(data)


def quat_wxyz_to_rot_matrix(q_wxyz: Any) -> np.ndarray:
    w, x, y, z = (float(v) for v in q_wxyz)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm > 0.0:
        w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def world_to_body_vec(q_wxyz: Any, vec_world: Any) -> np.ndarray:
    rot = quat_wxyz_to_rot_matrix(q_wxyz)
    return rot.T @ np.asarray(vec_world, dtype=np.float64).reshape(3)


def quat_wxyz_to_xyzw(q_wxyz: Any) -> tuple[float, float, float, float]:
    w, x, y, z = (float(v) for v in q_wxyz)
    return (x, y, z, w)


def quat_xyzw_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def twist_to_ackermann(linear_x: float, angular_z: float, wheelbase: float) -> tuple[float, float]:
    speed = float(linear_x)
    if abs(angular_z) < 1e-6 or wheelbase <= 0.0:
        return (0.0, speed)
    denom = max(abs(speed), 0.5)
    sign = -1.0 if speed < 0.0 else 1.0
    steering = math.atan2(wheelbase * float(angular_z) * sign, denom)
    return (steering, speed)
