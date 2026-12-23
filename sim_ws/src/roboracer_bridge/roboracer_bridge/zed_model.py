"""ROS-free pieces of the ZED X emulation: frames, intrinsics, clouds, poses.

Formats follow stereolabs/zed-ros2-wrapper (zed_components) and the ZED X entry of
stereolabs/zed-ros2-description (urdf/zed_macro.urdf.xacro):

* Images are rectified pinhole views: ``plumb_bob`` with five zero coefficients,
  identity R, right P[3] = -fx * baseline.
* Depth is 32FC1 metres along the optical axis. +inf = too far, -inf = too close,
  NaN = no measurement.
* Point clouds use ROS axes (x forward, y left, z up) in ``<cam>_left_camera_frame``,
  with fields x, y, z, rgb (all FLOAT32, 16-byte points). ``rgb`` holds the
  B, G, R, A bytes (the SDK's XYZBGRA layout). Organized, ``is_dense = false``,
  invalid points are NaN.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

# ZED X geometry from zed_macro.urdf.xacro (model == 'zedx', wide lens).
ZEDX_BASELINE = 0.12
ZEDX_HALF_HEIGHT = 0.016  # camera_link -> camera_center: z = height / 2 (height 0.032)
ZEDX_OPTICAL_OFFSET_X = 0.0122  # camera_center -> left/right camera frame, along x

# Optical frame rotation used by the ZED URDF: rpy = (-pi/2, 0, -pi/2).
OPTICAL_ROTATION_XYZW = (-0.5, 0.5, -0.5, 0.5)

# Point cloud sizes of the wrapper's point_cloud_res modes (sl_types.hpp: NEURAL_W/H = 896x512).
POINT_CLOUD_SIZES = {"COMPACT": (448, 256), "REDUCED": (224, 128)}


@dataclass(frozen=True)
class ZedFrames:
    """Frame IDs exactly as the wrapper names them for ``camera_name``."""

    camera_name: str = "zed"

    def _f(self, suffix: str) -> str:
        return f"{self.camera_name}_{suffix}"

    @property
    def camera_link(self) -> str:
        return self._f("camera_link")

    @property
    def camera_center(self) -> str:
        return self._f("camera_center")

    @property
    def left(self) -> str:
        return self._f("left_camera_frame")

    @property
    def left_optical(self) -> str:
        return self._f("left_camera_frame_optical")

    @property
    def right(self) -> str:
        return self._f("right_camera_frame")

    @property
    def right_optical(self) -> str:
        return self._f("right_camera_frame_optical")

    @property
    def imu(self) -> str:
        return self._f("imu_link")


def zed_static_transforms(
    frames: ZedFrames,
) -> list[tuple[str, str, tuple[float, float, float], tuple[float, float, float, float]]]:
    """The camera's internal frame tree: (parent, child, xyz, quat_xyzw)."""
    ident = (0.0, 0.0, 0.0, 1.0)
    half_b = ZEDX_BASELINE / 2.0
    return [
        (frames.camera_link, frames.camera_center, (0.0, 0.0, ZEDX_HALF_HEIGHT), ident),
        (frames.camera_center, frames.left, (ZEDX_OPTICAL_OFFSET_X, half_b, 0.0), ident),
        (frames.camera_center, frames.right, (ZEDX_OPTICAL_OFFSET_X, -half_b, 0.0), ident),
        (frames.left, frames.left_optical, (0.0, 0.0, 0.0), OPTICAL_ROTATION_XYZW),
        (frames.right, frames.right_optical, (0.0, 0.0, 0.0), OPTICAL_ROTATION_XYZW),
    ]


def imu_transform(frames: ZedFrames) -> tuple[str, str, tuple[float, float, float], tuple[float, float, float, float]]:
    """left camera -> IMU. The real wrapper reads this from factory calibration;
    the sim puts the IMU at the camera center."""
    return (
        frames.left,
        frames.imu,
        (-ZEDX_OPTICAL_OFFSET_X, -ZEDX_BASELINE / 2.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    )


def camera_link_from_lens_midpoint(
    lens_midpoint_xyz: Sequence[float],
    quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
) -> np.ndarray:
    """base -> zed_camera_link offset, given the point midway between the lenses.

    vehicle.xml puts the ``zed`` camera at the lens midpoint; the URDF puts that
    point at camera_link + (optical_offset_x, 0, height / 2), in the camera's
    own frame (``quat_xyzw``: its orientation in base_link, ROS body axes).
    """
    p = np.asarray(lens_midpoint_xyz, dtype=np.float64)
    return p - quat_to_mat(quat_xyzw) @ np.array([ZEDX_OPTICAL_OFFSET_X, 0.0, ZEDX_HALF_HEIGHT])


# ---------------------------------------------------------------- intrinsics


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_fovy(cls, width: int, height: int, fovy_deg: float) -> Intrinsics:
        """MuJoCo pinhole: square pixels, principal point at the image center."""
        fy = float(height) / (2.0 * math.tan(math.radians(fovy_deg) / 2.0))
        return cls(int(width), int(height), fy, fy, width / 2.0, height / 2.0)


def camera_info_fields(intr: Intrinsics, baseline: float = 0.0, right: bool = False) -> dict:
    """CameraInfo fields as the wrapper fills them for rectified images."""
    tx = -intr.fx * baseline if right else 0.0
    return {
        "width": intr.width,
        "height": intr.height,
        "distortion_model": "plumb_bob",
        "d": [0.0] * 5,
        "k": [intr.fx, 0.0, intr.cx, 0.0, intr.fy, intr.cy, 0.0, 0.0, 1.0],
        "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "p": [intr.fx, 0.0, intr.cx, tx, 0.0, intr.fy, intr.cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }


# ---------------------------------------------------------------- images, depth, clouds


def rgb_to_bgra(rgb: np.ndarray) -> np.ndarray:
    h, w, _ = rgb.shape
    out = np.empty((h, w, 4), dtype=np.uint8)
    out[..., 0] = rgb[..., 2]
    out[..., 1] = rgb[..., 1]
    out[..., 2] = rgb[..., 0]
    out[..., 3] = 255
    return out


def rgb_to_bgr(rgb: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(rgb[..., ::-1])


def zed_depth(depth_m: np.ndarray, min_depth: float, max_depth: float) -> np.ndarray:
    """ZED depth conventions: +inf beyond max_depth (sky too), -inf below min_depth."""
    d = np.array(depth_m, dtype=np.float32, copy=True)
    d[~np.isfinite(d)] = np.nan
    d[d > max_depth] = np.inf
    d[d < min_depth] = -np.inf
    return d


def sample_grid(width: int, height: int, out_w: int, out_h: int) -> tuple[np.ndarray, np.ndarray]:
    """Pixel indices (u, v) that resample a WxH image to out_w x out_h (nearest)."""
    u = np.minimum(((np.arange(out_w) + 0.5) * width / out_w).astype(np.intp), width - 1)
    v = np.minimum(((np.arange(out_h) + 0.5) * height / out_h).astype(np.intp), height - 1)
    return u, v


def depth_to_points(
    depth: np.ndarray, intr: Intrinsics, u: np.ndarray, v: np.ndarray
) -> np.ndarray:
    """Back-project sampled pixels into ROS camera axes (x fwd, y left, z up).

    Returns (len(v), len(u), 3) float32; non-finite depths give NaN points.
    """
    z = depth[np.ix_(v, u)].astype(np.float32)
    valid = np.isfinite(z)
    z = np.where(valid, z, np.nan)
    x_opt = (u[None, :].astype(np.float32) - intr.cx) / intr.fx * z
    y_opt = (v[:, None].astype(np.float32) - intr.cy) / intr.fy * z
    pts = np.empty(z.shape + (3,), dtype=np.float32)
    pts[..., 0] = z
    pts[..., 1] = -x_opt
    pts[..., 2] = -y_opt
    return pts


def pack_xyz_bgra(points: np.ndarray, bgra: np.ndarray) -> bytes:
    """Pack (..., 3) float32 points and (..., 4) uint8 BGRA into x,y,z,rgb records."""
    n = points.shape[:-1]
    out = np.empty(n + (4,), dtype=np.uint32)
    out[..., :3] = np.ascontiguousarray(points, dtype=np.float32).view(np.uint32)
    out[..., 3] = np.ascontiguousarray(bgra, dtype=np.uint8).view(np.uint32)[..., 0]
    return out.tobytes()


# ---------------------------------------------------------------- poses


def quat_to_mat(q_xyzw: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(c) for c in q_xyzw)
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def mat_to_quat(m: np.ndarray) -> tuple[float, float, float, float]:
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    return (float(x), float(y), float(z), float(w))


def make_tf(position: Sequence[float], q_xyzw: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = quat_to_mat(q_xyzw)
    t[:3, 3] = np.asarray(position, dtype=np.float64)
    return t


def inv_tf(t: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    r = t[:3, :3]
    out[:3, :3] = r.T
    out[:3, 3] = -r.T @ t[:3, 3]
    return out


def tf_parts(t: np.ndarray) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    return t[:3, 3].copy(), mat_to_quat(t[:3, :3])


def yaw_only(t: np.ndarray) -> np.ndarray:
    """Keep translation and heading, drop roll/pitch (a gravity-aligned frame)."""
    yaw = math.atan2(t[1, 0], t[0, 0])
    out = np.eye(4)
    c, s = math.cos(yaw), math.sin(yaw)
    out[:2, :2] = [[c, -s], [s, c]]
    out[:3, 3] = t[:3, 3]
    return out


@dataclass
class ZedPoseState:
    """Camera-link poses the way the ZED positional tracking reports them.

    The map frame starts at the first camera-link pose, gravity aligned (ZED
    initial_base_pose = 0). ``pose`` is the corrected map pose (truth here:
    area memory and loop closure assumed to work). ``odom`` is the VIO pose,
    equal to ``pose`` unless a drifting base pose is given. map->odom ties them.
    """

    base_to_camera: np.ndarray
    world_to_map: np.ndarray | None = None

    def update(
        self, world_base_true: np.ndarray, world_base_odom: np.ndarray | None = None
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return (map_T_cam, odom_T_cam, map_T_odom)."""
        w_cam = world_base_true @ self.base_to_camera
        if self.world_to_map is None:
            self.world_to_map = inv_tf(yaw_only(w_cam))
        map_cam = self.world_to_map @ w_cam
        if world_base_odom is None:
            return map_cam, map_cam.copy(), np.eye(4)
        odom_cam = self.world_to_map @ world_base_odom @ self.base_to_camera
        return map_cam, odom_cam, map_cam @ inv_tf(odom_cam)


def camera_twist(
    v_base: Sequence[float], w_base: Sequence[float], base_to_camera: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Rigid-body velocity of the camera link expressed in its own frame."""
    r = base_to_camera[:3, :3]
    lever = base_to_camera[:3, 3]
    w = np.asarray(w_base, dtype=np.float64)
    v = np.asarray(v_base, dtype=np.float64) + np.cross(w, lever)
    return r.T @ v, r.T @ w


# ---------------------------------------------------------------- scheduling


class RateGate:
    """Fires at an average of ``hz`` on irregular ticks (0 = every tick)."""

    def __init__(self, hz: float) -> None:
        self.period = 1.0 / hz if hz > 0 else 0.0
        self._last: float | None = None

    def due(self, t: float) -> bool:
        if self.period <= 0.0:
            return True
        if self._last is None or t - self._last > 2.0 * self.period or t < self._last:
            self._last = t  # first tick, long gap or time reset
            return True
        if t - self._last >= self.period - 1e-6:
            self._last += self.period
            return True
        return False


def render_views(left: bool, right: bool, depth: bool, point_cloud: bool) -> list[str]:
    """Sim views (render passes) the enabled ZED streams need.

    The point cloud is built from the left depth and coloured from the left image.
    """
    views = []
    if left or point_cloud:
        views.append("left")
    if right:
        views.append("right")
    if depth or point_cloud:
        views.append("depth")
    return views
