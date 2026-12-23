"""RoboRacer Sim worker process (runs under uv / Python 3.13).

Runs ``roboracer_sim`` (with optional live 3-D browser viewer on port 8766),
accepts Ackermann and control commands over a local TCP socket, and streams
full vehicle state, IMU, 2-D LiDAR, RGB/depth camera frames, joint states,
and racing telemetry to the ROS 2 bridge node.
"""

from __future__ import annotations

import argparse
import gc
import json
import math
import os
import socket
import sys
import threading
import time
from collections.abc import Sequence
from typing import Any

import numpy as np

from roboracer_bridge.protocol import send_frame, world_to_body_vec


def _camera_model(model: Any) -> Any:
    """A copy of ``model`` for camera rendering, with the world's solid objects visible.

    Track props (cones, trees, barriers placed in the map editor) exist in the
    physics only as static collision boxes in geom group 3, which MuJoCo hides
    by default (vehicle.xml puts collision geoms there too). The browser
    viewer draws their meshes separately. Like the sim's own depth camera
    (``depth_scene``), show every static world geom that collides; the car's
    collision geoms stay hidden, so they don't cover the lens. Only primitive
    shapes: the terrain's collision plane / heightfield and collision meshes
    duplicate visuals that are already drawn (in colour).
    """
    import copy

    import mujoco

    g = mujoco.mjtGeom
    primitives = [g.mjGEOM_BOX, g.mjGEOM_SPHERE, g.mjGEOM_CAPSULE, g.mjGEOM_CYLINDER, g.mjGEOM_ELLIPSOID]
    cam_model = copy.deepcopy(model)
    world = cam_model.geom_bodyid == 0
    solid = (cam_model.geom_contype != 0) | (cam_model.geom_conaffinity != 0)
    hidden = cam_model.geom_group >= 3
    primitive = np.isin(cam_model.geom_type, [int(t) for t in primitives])
    cam_model.geom_group[world & solid & hidden & primitive] = 0
    return cam_model


def _open_rgb_renderer(model: Any, width: int, height: int) -> tuple[Any, Any, Any]:
    """Try creating a MuJoCo offscreen RGB renderer: (renderer, mj_data, camera model) or Nones."""
    import mujoco
    from roboracer_sim.replay.depth_camera import _offscreen_renderer

    try:
        model = _camera_model(model)
        renderer = _offscreen_renderer(mujoco, model, height, width)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera="zed")
        renderer.render()
        return renderer, data, model
    except Exception as exc:
        print(f"[sim_worker] RGB camera disabled ({exc})", flush=True)
        return None, None, None


class _StereoRenderer:
    """Renders a ZED X style stereo pair (plus left metric depth) from the ``zed`` camera.

    The model's ``zed`` camera sits midway between the two lenses, so each view
    moves it half a baseline along its own right axis. Rectified pinhole views:
    no distortion, parallel optical axes, same intrinsics for both eyes.
    """

    def __init__(self, model: Any, width: int, height: int, baseline: float) -> None:
        import mujoco
        from roboracer_sim.replay.depth_camera import _offscreen_renderer

        self._mujoco = mujoco
        self.model = model = _camera_model(model)
        self.baseline = float(baseline)
        # The default offscreen framebuffer is 1280x720; grow it for larger images.
        model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), int(width))
        model.vis.global_.offheight = max(int(model.vis.global_.offheight), int(height))
        self.renderer = _offscreen_renderer(mujoco, model, height, width)
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)

    def _render(self, lateral_offset: float, depth: bool) -> np.ndarray:
        r = self.renderer
        if depth:
            r.enable_depth_rendering()
        else:
            r.disable_depth_rendering()
        r.update_scene(self.data, camera="zed")
        # Mono rendering uses the mean of the two GL cameras: move both.
        for cam in r.scene.camera:
            right = np.cross(np.asarray(cam.forward), np.asarray(cam.up))
            cam.pos[:] = np.asarray(cam.pos) + lateral_offset * right
        return r.render()

    VIEWS = ("left", "right", "depth")

    def render(
        self, qpos: np.ndarray, views: Sequence[str] = VIEWS
    ) -> dict[str, np.ndarray]:
        """Render the requested views: ``left``/``right`` RGB (uint8 HxWx3) and
        ``depth`` (left eye, float32 metres along the optical axis). Each view
        is a full render pass, so leaving one out saves its cost."""
        self.data.qpos[:] = qpos
        self._mujoco.mj_kinematics(self.model, self.data)
        self._mujoco.mj_camlight(self.model, self.data)
        half = 0.5 * self.baseline
        out: dict[str, np.ndarray] = {}
        if "left" in views:
            out["left"] = np.ascontiguousarray(self._render(-half, depth=False), dtype=np.uint8)
        if "right" in views:
            out["right"] = np.ascontiguousarray(self._render(+half, depth=False), dtype=np.uint8)
        if "depth" in views:
            out["depth"] = np.ascontiguousarray(self._render(-half, depth=True), dtype=np.float32)
        return out

    def close(self) -> None:
        try:
            self.renderer.close()
        except Exception:
            pass


class SimServer:
    """Manages the TCP connection and command queue for the sim loop."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self.lock = threading.Lock()
        self.steering = 0.0
        self.speed = 0.0
        self.drive_active = False
        self.reset_requested = False
        self.place_pose: tuple[float, float, float] | None = None
        self.paused = False
        self.rate = 1.0
        self.client: socket.socket | None = None
        self.stop_event = threading.Event()
        self._server_sock: socket.socket | None = None

    def start(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.listen(1)
        sock.settimeout(0.5)
        self._server_sock = sock
        thread = threading.Thread(target=self._accept_loop, name="sim-tcp-accept", daemon=True)
        thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        with self.lock:
            if self.client is not None:
                try:
                    self.client.close()
                except OSError:
                    pass
                self.client = None
        if self._server_sock is not None:
            try:
                self._server_sock.close()
            except OSError:
                pass

    def _accept_loop(self) -> None:
        assert self._server_sock is not None
        while not self.stop_event.is_set():
            try:
                conn, _ = self._server_sock.accept()
            except TimeoutError:
                continue
            except OSError:
                break
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                if self.client is not None:
                    try:
                        self.client.close()
                    except OSError:
                        pass
                self.client = conn
            reader = threading.Thread(
                target=self._read_commands, args=(conn,), name="sim-tcp-read", daemon=True
            )
            reader.start()

    def _read_commands(self, conn: socket.socket) -> None:
        buf = b""
        try:
            while not self.stop_event.is_set():
                chunk = conn.recv(4096)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    if not line.strip():
                        continue
                    try:
                        msg = json.loads(line.decode("utf-8"))
                    except json.JSONDecodeError:
                        continue
                    self._handle_command(msg)
        except OSError:
            pass
        finally:
            with self.lock:
                if self.client is conn:
                    self.client = None
            try:
                conn.close()
            except OSError:
                pass

    def _handle_command(self, msg: dict[str, Any]) -> None:
        cmd_type = msg.get("type")
        with self.lock:
            if cmd_type == "drive":
                self.steering = float(msg.get("steering", 0.0))
                self.speed = float(msg.get("speed", 0.0))
                self.drive_active = True
            elif cmd_type == "reset":
                self.reset_requested = True
                self.steering = 0.0
                self.speed = 0.0
                self.drive_active = False
            elif cmd_type == "place":
                self.place_pose = (
                    float(msg["x"]),
                    float(msg["y"]),
                    float(msg["yaw"]),
                )
                self.steering = 0.0
                self.speed = 0.0
                self.drive_active = False
            elif cmd_type == "pause":
                self.paused = bool(msg.get("paused", False))
            elif cmd_type == "rate":
                rate = float(msg.get("rate", 1.0))
                if math.isfinite(rate) and rate > 0.0:
                    self.rate = rate

    def publish(self, header: dict[str, Any], buffers: list[bytes]) -> None:
        with self.lock:
            conn = self.client
        if conn is None:
            return
        try:
            send_frame(conn, header, buffers)
        except OSError:
            with self.lock:
                if self.client is conn:
                    self.client = None
            try:
                conn.close()
            except OSError:
                pass


def _xml_lidar_mount() -> dict[str, float]:
    """``mount_x``/``mount_z`` for LidarConfig from the ``lidar`` site in vehicle.xml.

    The sim's 2-D lidar is cast from LidarConfig's mount (forward and up in the
    chassis frame, no sideways offset or tilt), not from the site, so read the
    site here: the car XML stays the single source of truth for sensor mounts.
    """
    import xml.etree.ElementTree as ET

    from roboracer_sim.model import VEHICLE_XML_PATH

    try:
        root = ET.parse(VEHICLE_XML_PATH).getroot()
        chassis = root.find(".//body[@name='chassis']")
        site = chassis.find("site[@name='lidar']") if chassis is not None else None
        if site is None:
            raise ValueError("no <site name='lidar'> directly in body 'chassis'")
        x, y, z = (float(v) for v in site.get("pos", "0 0 0").split())
        if abs(y) > 1e-9 or any(site.get(k) for k in ("quat", "euler", "axisangle", "xyaxes", "zaxis")):
            print(
                "[sim_worker] lidar site has a sideways offset or rotation; the sim's 2-D lidar "
                "only models forward/up mounts, so those are ignored",
                flush=True,
            )
        return {"mount_x": x, "mount_z": z}
    except Exception as exc:
        print(f"[sim_worker] lidar mount from vehicle.xml failed ({exc}); using LidarConfig defaults", flush=True)
        return {}


def _base_frame(env: Any) -> tuple[np.ndarray, np.ndarray]:
    """The XML's ``base_link`` site (rear axle) in the chassis body frame.

    Returns ``(p, R)``: position and rotation of base_link relative to the
    chassis origin. Falls back to the chassis origin if the site is missing.
    """
    import mujoco

    model = env.model_mujoco
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "base_link")
    chassis = int(env.model_ids.chassis_body)
    if site < 0 or int(model.site_bodyid[site]) != chassis:
        print("[sim_worker] no <site name='base_link'> in body 'chassis'; base_link = chassis origin", flush=True)
        return np.zeros(3), np.eye(3)
    p = np.array(model.site_pos[site], dtype=np.float64)
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, np.asarray(model.site_quat[site], dtype=np.float64))
    r = r.reshape(3, 3)
    if not np.allclose(r, np.eye(3), atol=1e-6):
        print("[sim_worker] WARNING: base_link site is rotated; /initialpose ignores that rotation", flush=True)
    return p, r


def _sensor_mounts(env: Any, base: tuple[np.ndarray, np.ndarray]) -> dict[str, dict[str, list[float]]]:
    """Sensor poses in the base_link frame (the XML's ``base_link`` site), from the compiled car model.

    ``camera`` is the ``zed`` camera (the lens midpoint) with a ROS body-frame
    orientation (x forward, y left, z up); ``lidar`` is where the sim actually
    casts the scan from (LidarConfig, read from the XML's ``lidar`` site).
    """
    import mujoco

    model = env.model_mujoco
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)  # fills cam_xpos / cam_xmat
    chassis = int(env.model_ids.chassis_body)
    p_c, r_c = data.xpos[chassis].copy(), data.xmat[chassis].reshape(3, 3).copy()
    # World pose of base_link = chassis pose composed with the site offset.
    p_b, r_b = p_c + r_c @ base[0], r_c @ base[1]

    def rel(pos: np.ndarray, mat: np.ndarray) -> dict[str, list[float]]:
        xyz = r_b.T @ (np.asarray(pos) - p_b)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, (r_b.T @ mat).ravel())  # wxyz
        return {"xyz": [float(v) for v in xyz], "quat_xyzw": [float(quat[1]), float(quat[2]), float(quat[3]), float(quat[0])]}

    mounts: dict[str, dict[str, list[float]]] = {}
    imu = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "imu")
    if imu >= 0:
        mounts["imu"] = rel(data.site_xpos[imu], data.site_xmat[imu].reshape(3, 3))
    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "zed")
    if cam >= 0:
        # MuJoCo camera axes: x right, y up, looking along -z. ROS body frame:
        # x forward (-z_cam), y left (-x_cam), z up (y_cam).
        m = data.cam_xmat[cam].reshape(3, 3)
        ros = np.stack([-m[:, 2], -m[:, 0], m[:, 1]], axis=1)
        mounts["camera"] = rel(data.cam_xpos[cam], ros)
    lidar = env.config.lidar
    if lidar.enabled:
        # LidarConfig's mount is in the chassis frame, facing chassis +x.
        mounts["lidar"] = rel(p_c + r_c @ np.array([float(lidar.mount_x), 0.0, float(lidar.mount_z)]), r_c)
    return mounts


def chassis_place(place: tuple[float, float, float], base_xyz: Sequence[float]) -> tuple[float, float, float]:
    """A requested base_link pose (x, y, yaw) as the chassis-origin pose reset_at expects."""
    x, y, yaw = place
    bx, by = float(base_xyz[0]), float(base_xyz[1])
    c, s = math.cos(yaw), math.sin(yaw)
    return x - (c * bx - s * by), y - (s * bx + c * by), yaw


def _quat_wxyz_to_mat(q: Sequence[float]) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _mat_to_quat_wxyz(r: np.ndarray) -> np.ndarray:
    import mujoco

    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(r, dtype=np.float64).ravel())
    return q


def _joint_metadata(model: Any, model_ids: Any) -> tuple[list[str], list[int], list[int]]:
    import mujoco

    joint_ids = [
        model_ids.steering_command_joint,
        *model_ids.steering_joints,
        *model_ids.suspension_joints,
        *model_ids.wheel_joints,
    ]
    names: list[str] = []
    qpos_idx: list[int] = []
    qvel_idx: list[int] = []
    for jid in joint_ids:
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(jid))
        names.append(name or f"joint_{jid}")
        qpos_idx.append(int(model.jnt_qposadr[jid]))
        qvel_idx.append(int(model.jnt_dofadr[jid]))
    return names, qpos_idx, qvel_idx


def _scalar(val: Any, default: float = 0.0) -> float:
    if val is None:
        return default
    arr = np.asarray(val)
    if arr.size == 0:
        return default
    v = float(arr.reshape(-1)[0])
    return v if math.isfinite(v) else default


def _optional_scalar(val: Any) -> float | None:
    if val is None:
        return None
    arr = np.asarray(val)
    if arr.size == 0:
        return None
    v = float(arr.reshape(-1)[0])
    return v if math.isfinite(v) else None


class _BridgePublisher:
    """Packages step outputs into binary frames for the ROS 2 bridge node."""

    def __init__(
        self,
        *,
        env: Any,
        server: SimServer,
        lidar_enabled: bool,
        camera_enabled: bool,
        camera_width: int,
        camera_height: int,
        camera_fps: float,
        stereo: bool = False,
        stereo_baseline: float = 0.12,
        stereo_views: Sequence[str] = _StereoRenderer.VIEWS,
        camera_fovy: float = 0.0,
    ) -> None:
        import mujoco
        from roboracer_sim.replay.depth_camera import DepthCameraConfig, open_depth_camera

        self._options = dict(
            server=server,
            lidar_enabled=lidar_enabled,
            camera_enabled=camera_enabled,
            camera_width=camera_width,
            camera_height=camera_height,
            camera_fps=camera_fps,
            stereo=stereo,
            stereo_baseline=stereo_baseline,
            stereo_views=stereo_views,
            camera_fovy=camera_fovy,
        )
        self.env = env
        self.stereo_views = tuple(v for v in _StereoRenderer.VIEWS if v in stereo_views)
        self.server = server
        self.lidar_enabled = lidar_enabled
        self.camera_enabled = camera_enabled
        self.dt = float(env.control_timestep)
        self.cam_period = 1.0 / max(camera_fps, 1.0)
        self.last_cam_time = -self.cam_period
        self.sim_time = 0.0
        self.step_idx = 0
        self.prev_vel_world = np.zeros(3, dtype=np.float64)

        self.base_xyz, self.base_rot = _base_frame(env)
        self.mounts = _sensor_mounts(env, (self.base_xyz, self.base_rot))
        self.joint_names, self.joint_qpos_idx, self.joint_qvel_idx = _joint_metadata(
            env.model_mujoco, env.model_ids
        )
        zed_cam_id = int(mujoco.mj_name2id(env.model_mujoco, mujoco.mjtObj.mjOBJ_CAMERA, "zed"))
        if camera_fovy > 0.0 and zed_cam_id >= 0:
            # Vertical FOV override (vehicle.xml uses 70 deg; a ZED X is ~80 deg).
            env.model_mujoco.cam_fovy[zed_cam_id] = float(camera_fovy)
        self.cam_fovy = (
            float(env.model_mujoco.cam_fovy[zed_cam_id]) if zed_cam_id >= 0 else 70.0
        )

        self._mujoco = mujoco
        self.depth_cam = None
        self.rgb_renderer = None
        self.rgb_data = None
        self.rgb_model = None
        self.stereo: _StereoRenderer | None = None
        if self.camera_enabled and stereo:
            try:
                self.stereo = _StereoRenderer(
                    env.model_mujoco, camera_width, camera_height, stereo_baseline
                )
                self.stereo.render(np.asarray(self.stereo.data.qpos), self.stereo_views)
                print(
                    f"[sim_worker] Stereo camera: {camera_width}x{camera_height} @ {camera_fps:g} Hz, "
                    f"baseline {stereo_baseline:g} m, vertical FOV {self.cam_fovy:g} deg, "
                    f"rendering {', '.join(self.stereo_views) or 'nothing (pose only)'}",
                    flush=True,
                )
            except Exception as exc:
                print(f"[sim_worker] Stereo camera disabled ({exc})", flush=True)
                self.stereo = None
        elif self.camera_enabled:
            self.depth_cam = open_depth_camera(
                env.model_mujoco,
                DepthCameraConfig(
                    camera="zed",
                    width=camera_width,
                    height=camera_height,
                ),
            )
            self.rgb_renderer, self.rgb_data, self.rgb_model = _open_rgb_renderer(
                env.model_mujoco, camera_width, camera_height
            )
            print(
                f"[sim_worker] Camera: depth={'on' if self.depth_cam is not None else 'off'}, "
                f"rgb={'on' if self.rgb_renderer is not None else 'off'} "
                f"({camera_width}x{camera_height})",
                flush=True,
            )

    def _advance_cam_schedule(self) -> None:
        # Advance by whole periods so the average rate is camera_fps even when the
        # period is not a multiple of the control step (15 Hz on 50 Hz steps).
        self.last_cam_time += self.cam_period
        if self.sim_time - self.last_cam_time > 2.0 * self.cam_period:
            self.last_cam_time = self.sim_time

    def rebind(self, env: Any) -> None:
        """Switch to a rebuilt physics (the viewer's map editor adding props).

        Reopens the cameras on the new model, so they see the new props; sim
        time carries on.
        """
        sim_time, last_cam, step_idx = self.sim_time, self.last_cam_time, self.step_idx
        prev_vel = self.prev_vel_world
        self.close()
        self.__init__(env=env, **self._options)
        self.sim_time, self.last_cam_time, self.step_idx = sim_time, last_cam, step_idx
        self.prev_vel_world = prev_vel
        print("[sim_worker] Physics rebuilt (map props changed): cameras reopened", flush=True)

    def reset_tracking(self) -> None:
        self.step_idx = 0
        self.prev_vel_world = np.zeros(3, dtype=np.float64)

    def close(self) -> None:
        if self.depth_cam is not None:
            self.depth_cam.close()
            self.depth_cam = None
        if self.stereo is not None:
            self.stereo.close()
            self.stereo = None
        if self.rgb_renderer is not None:
            try:
                self.rgb_renderer.close()
            except Exception:
                pass
            self.rgb_renderer = self.rgb_data = self.rgb_model = None

    def emit(self, state: Any, action: np.ndarray, reward: Any, info: Any) -> None:
        import jax

        self.step_idx += 1
        self.sim_time += self.dt

        qpos = np.asarray(jax.device_get(state.data.qpos), dtype=np.float64)
        qvel = np.asarray(jax.device_get(state.data.qvel), dtype=np.float64)

        # The free joint is the chassis origin; ROS base_link is the XML's
        # base_link site (rear axle), a fixed offset in the chassis frame.
        chassis_quat = qpos[3:7]
        r_wc = _quat_wxyz_to_mat(chassis_quat)
        r_cb = self.base_rot
        pos = qpos[0:3] + r_wc @ self.base_xyz
        quat_wxyz = _mat_to_quat_wxyz(r_wc @ r_cb)
        vel_world = qvel[0:3]
        ang_vel_chassis = qvel[3:6]  # free-joint angular velocity is in the body frame
        vel_chassis = world_to_body_vec(chassis_quat, vel_world)
        # Velocity of the base_link point: v + w x r, then into base_link axes.
        vel_body = r_cb.T @ (vel_chassis + np.cross(ang_vel_chassis, self.base_xyz))
        ang_vel_body = r_cb.T @ ang_vel_chassis

        # Accelerometer: the chassis origin's motion (no lever arm), in base_link axes.
        accel_world = (vel_world - self.prev_vel_world) / self.dt
        self.prev_vel_world = vel_world.copy()
        specific_force_body = r_cb.T @ world_to_body_vec(
            chassis_quat, accel_world + np.array([0.0, 0.0, 9.81], dtype=np.float64)
        )

        buffers: list[bytes] = []
        lidar_meta: dict[str, Any] | None = None
        if self.lidar_enabled:
            raw_scan = getattr(info, "lidar_scan", None)
            if raw_scan is not None and np.size(raw_scan) > 0:
                scan_arr = np.ascontiguousarray(jax.device_get(raw_scan), dtype=np.float32)
                lidar_cfg = self.env.config.lidar
                lidar_meta = {
                    "offset": sum(len(b) for b in buffers),
                    "length": scan_arr.nbytes,
                    "num_beams": int(scan_arr.size),
                    "angle_min": -float(lidar_cfg.fov) / 2.0,
                    "angle_max": float(lidar_cfg.fov) / 2.0,
                    "angle_increment": float(lidar_cfg.angle_increment),
                    "range_min": 0.0,
                    "range_max": float(lidar_cfg.max_range),
                }
                buffers.append(scan_arr.tobytes())

        rgb_meta: dict[str, Any] | None = None
        rgb_right_meta: dict[str, Any] | None = None
        zed_frame: dict[str, Any] | None = None
        depth_meta: dict[str, Any] | None = None
        cam_due = self.camera_enabled and (
            self.sim_time - self.last_cam_time >= self.cam_period - 1e-6
        )
        if cam_due and self.stereo is not None:
            self._advance_cam_schedule()
            # Every camera tick is announced, even with no views rendered: the
            # ZED pose/odom/TF are published per grab.
            zed_frame = {
                "width": int(self.stereo.renderer.width),
                "height": int(self.stereo.renderer.height),
                "fovy": self.cam_fovy,
                "baseline": self.stereo.baseline,
            }
            try:
                views = self.stereo.render(qpos, self.stereo_views)
                metas: dict[str, dict[str, Any]] = {}
                for name, img in views.items():
                    metas[name] = {
                        "offset": sum(len(b) for b in buffers),
                        "length": img.nbytes,
                        "width": int(img.shape[1]),
                        "height": int(img.shape[0]),
                        "fovy": self.cam_fovy,
                        "baseline": self.stereo.baseline,
                    }
                    buffers.append(img.tobytes())
                rgb_meta, rgb_right_meta, depth_meta = (
                    metas.get("left"), metas.get("right"), metas.get("depth")
                )
                if depth_meta is not None:
                    depth_meta["metric"] = True  # raw metres; sky = far clip plane
            except Exception as exc:
                print(f"[sim_worker] Stereo render failed: {exc}", flush=True)
        elif cam_due:
            self._advance_cam_schedule()
            if self.rgb_renderer is not None and self.rgb_data is not None:
                try:
                    self.rgb_data.qpos[:] = qpos
                    self._mujoco.mj_kinematics(self.rgb_model, self.rgb_data)
                    self._mujoco.mj_camlight(self.rgb_model, self.rgb_data)
                    self.rgb_renderer.update_scene(self.rgb_data, camera="zed")
                    rgb_img = np.ascontiguousarray(self.rgb_renderer.render(), dtype=np.uint8)
                    rgb_meta = {
                        "offset": sum(len(b) for b in buffers),
                        "length": rgb_img.nbytes,
                        "width": int(rgb_img.shape[1]),
                        "height": int(rgb_img.shape[0]),
                        "fovy": self.cam_fovy,
                    }
                    buffers.append(rgb_img.tobytes())
                except Exception:
                    pass

            if self.depth_cam is not None:
                try:
                    depth_norm = self.depth_cam.render(qpos)
                    depth_m = np.ascontiguousarray(
                        np.asarray(depth_norm, dtype=np.float32)
                        * float(self.depth_cam.config.depth_max),
                        dtype=np.float32,
                    )
                    depth_meta = {
                        "offset": sum(len(b) for b in buffers),
                        "length": depth_m.nbytes,
                        "width": int(depth_m.shape[1]),
                        "height": int(depth_m.shape[0]),
                        "fovy": self.cam_fovy,
                    }
                    buffers.append(depth_m.tobytes())
                except Exception:
                    pass

        header = {
            "sim_time": self.sim_time,
            "dt": self.dt,
            "step": self.step_idx,
            "position": [float(v) for v in pos],
            "orientation_wxyz": [float(v) for v in quat_wxyz],
            "linear_velocity_body": [float(v) for v in vel_body],
            "angular_velocity_body": [float(v) for v in ang_vel_body],
            "linear_acceleration_body": [float(v) for v in specific_force_body],
            "joints": {
                "names": self.joint_names,
                "positions": [float(qpos[i]) for i in self.joint_qpos_idx],
                "velocities": [float(qvel[i]) for i in self.joint_qvel_idx],
            },
            "lidar": lidar_meta,
            "rgb": rgb_meta,
            "rgb_right": rgb_right_meta,
            "zed_frame": zed_frame,
            "sensor_mounts": self.mounts,
            "depth": depth_meta,
            "telemetry": {
                "steering_cmd": float(action[0]),
                "speed_cmd": float(action[1]),
                "speed": _scalar(info.speed),
                "track_speed": _scalar(info.track_speed),
                "target_speed": _scalar(info.target_speed),
                "slip": _scalar(info.slip),
                "lateral_error": _scalar(info.lateral_error),
                "vertical_error": _scalar(info.vertical_error),
                "heading_error": _scalar(info.heading_error),
                "pitch_error": _scalar(info.pitch_error),
                "progress": _scalar(info.progress),
                "progress_delta": _scalar(info.progress_delta),
                "lap_count": int(_scalar(info.lap_count)),
                "current_lap_time": _scalar(info.current_lap_time),
                "last_lap_time": _optional_scalar(info.last_lap_time),
                "best_lap_time": _optional_scalar(info.best_lap_time),
                "lap_completed": bool(_scalar(info.lap_completed)),
                "collision": bool(_scalar(info.collision)),
                "rollover": bool(_scalar(info.rollover)),
                "offroad": bool(_scalar(info.offroad)),
                "unrecoverable": bool(_scalar(info.unrecoverable)),
                "terminated": bool(_scalar(info.terminated)),
                "truncated": bool(_scalar(info.truncated)),
                "termination_code": int(_scalar(info.termination_code)),
                "surface_id": int(_scalar(info.surface_id)),
                "surface_traction": _scalar(info.surface_traction),
                "surface_rolling_resistance": _scalar(info.surface_rolling_resistance),
                "reward": _scalar(reward),
            },
        }
        self.server.publish(header, buffers)


def _run_with_viewer(args: argparse.Namespace, track_id: str, server: SimServer) -> None:
    """Run TeleopSession + FastAPI 3-D browser viewer alongside the ROS 2 bridge."""
    import uvicorn
    from roboracer_sim import LidarConfig
    from roboracer_sim.replay.teleop import TeleopSession, create_live_app

    session = TeleopSession(
        track_id,
        depth=args.camera,
        lidar=LidarConfig(enabled=args.lidar, preset=args.lidar_preset, **_xml_lidar_mount()),
        rate=args.rate,
    )
    publisher = _BridgePublisher(
        env=session.env,
        server=server,
        lidar_enabled=args.lidar,
        camera_enabled=args.camera,
        camera_width=args.camera_width,
        camera_height=args.camera_height,
        camera_fps=args.camera_fps,
        stereo=args.stereo,
        stereo_baseline=args.stereo_baseline,
        stereo_views=[v.strip() for v in args.stereo_views.split(",") if v.strip()],
        camera_fovy=args.camera_fovy,
    )

    class _RosStepProxy:
        def __init__(self, inner: Any) -> None:
            self.inner = inner

        def build(self) -> None:
            self.inner.build()

        def __call__(self, index: Any, state: Any, action: Any) -> tuple[Any, ...]:
            with server.lock:
                if server.reset_requested:
                    server.reset_requested = False
                    with session.shared.lock:
                        session.shared.restart = True
                if server.place_pose is not None:
                    place = chassis_place(server.place_pose, publisher.base_xyz)
                    server.place_pose = None
                    with session.shared.lock:
                        session.shared.place = place
                if server.drive_active:
                    action = np.asarray((server.steering, server.speed), dtype=np.float32)

            obs, next_state, reward, done, info = self.inner(index, state, action)
            publisher.emit(next_state, np.asarray(action, dtype=np.float32), reward, info)
            if not args.auto_reset:
                # Keep driving in ROS/teleop even if the car touches a wall.
                done = np.bool_(False)
            return obs, next_state, reward, done, info

    session._step = _RosStepProxy(session._step)  # type: ignore[assignment]

    # Placing props in the viewer's map editor rebuilds the physics and installs
    # a new env and step function (TeleopSession._install): wrap the new step
    # again, and reopen the cameras on the new model so they see the props.
    orig_install = session._install

    def _install(built: dict[str, Any], *args: Any, **kwargs: Any) -> None:
        orig_install(built, *args, **kwargs)
        if not isinstance(session._step, _RosStepProxy):
            session._step = _RosStepProxy(session._step)
        if session.env is not publisher.env:
            publisher.rebind(session.env)

    session._install = _install  # type: ignore[method-assign]
    print(f"[sim_worker] Preparing RoboRacer Sim on track '{track_id}'...", flush=True)
    session.prepare()
    gc.collect()
    gc.freeze()
    session.gc_frozen = True

    server.start()
    print(f"[sim_worker] ROS bridge TCP listening on {args.host}:{args.port}", flush=True)
    url = f"http://127.0.0.1:{args.viewer_port}/?run={session.live_run_id}&live=1"
    print(f"[sim_worker] Live 3-D browser viewer: {url}", flush=True)

    session.start()
    try:
        app = create_live_app(session, allow_edits=True)
        uvicorn.run(app, host=args.viewer_host, port=args.viewer_port, log_level="warning")
    finally:
        session.stop()
        publisher.close()
        server.stop()


def _run_headless(args: argparse.Namespace, track_id: str, server: SimServer) -> None:
    """Run headless MuJoCo C-engine loop without the browser viewer."""
    import jax
    from roboracer_sim import ActionConfig, EnvConfig, LidarConfig, TrackConfig, make
    from roboracer_sim.replay.teleop import _WorldStep

    config = EnvConfig(
        track=TrackConfig(track=track_id),
        action=ActionConfig(mode="physical"),
        lidar=LidarConfig(enabled=args.lidar, preset=args.lidar_preset, **_xml_lidar_mount()),
    )
    print(f"[sim_worker] Loading RoboRacer Sim (headless) on track '{track_id}'...", flush=True)
    env = make(config)
    reset_fn = jax.jit(env.reset)
    reset_at_fn = jax.jit(env.reset_at)
    world_step = _WorldStep(env)
    world_step.build()

    key = jax.random.PRNGKey(args.seed)
    _, state = reset_fn(key)
    # Compile the step before saying "ready" (its first call would otherwise
    # stall the first frame). Placement (/initialpose) compiles in the
    # background so it doesn't delay startup or freeze the sim on first use.
    # Both come from the on-disk cache after the first launch.
    t0 = time.perf_counter()
    world_step(np.int32(0), state, np.zeros(2, dtype=np.float32))
    _, state = reset_fn(key)  # discard the warm-up step
    print(f"[sim_worker] Physics compiled/loaded in {time.perf_counter() - t0:.1f} s", flush=True)
    threading.Thread(
        target=lambda: jax.block_until_ready(
            reset_at_fn(np.zeros(2, dtype=np.float32), np.float32(0.0))
        ),
        name="warm_reset_at",
        daemon=True,
    ).start()

    publisher = _BridgePublisher(
        env=env,
        server=server,
        lidar_enabled=args.lidar,
        camera_enabled=args.camera,
        camera_width=args.camera_width,
        camera_height=args.camera_height,
        camera_fps=args.camera_fps,
        stereo=args.stereo,
        stereo_baseline=args.stereo_baseline,
        stereo_views=[v.strip() for v in args.stereo_views.split(",") if v.strip()],
        camera_fovy=args.camera_fovy,
    )

    server.rate = max(args.rate, 1e-3)
    server.start()
    print(f"[sim_worker] Ready and listening on {args.host}:{args.port}", flush=True)

    dt = float(env.control_timestep)
    step_idx = 0
    deadline = time.perf_counter()

    try:
        while not server.stop_event.is_set():
            with server.lock:
                steering = server.steering
                speed_cmd = server.speed
                do_reset = server.reset_requested
                server.reset_requested = False
                place = server.place_pose
                server.place_pose = None
                paused = server.paused
                rate = server.rate

            if do_reset:
                _, state = reset_fn(key)
                step_idx = 0
                publisher.reset_tracking()
                deadline = time.perf_counter()

            if place is not None:
                px, py, pyaw = chassis_place(place, publisher.base_xyz)
                _, state = reset_at_fn(
                    np.asarray((px, py), dtype=np.float32),
                    np.float32(pyaw),
                )
                step_idx = 0
                publisher.reset_tracking()
                deadline = time.perf_counter()

            if paused:
                time.sleep(0.02)
                deadline = time.perf_counter()
                continue

            action = np.asarray((steering, speed_cmd), dtype=np.float32)
            step_idx += 1
            _, state, reward, done, info = world_step(np.int32(step_idx), state, action)
            publisher.emit(state, action, reward, info)

            if args.auto_reset and bool(np.asarray(done)):
                _, state = reset_fn(key)
                step_idx = 0
                publisher.reset_tracking()

            deadline += dt / rate
            sleep_for = deadline - time.perf_counter()
            if sleep_for > 0.0:
                time.sleep(sleep_for)
            elif sleep_for < -0.25:
                deadline = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        publisher.close()
        server.stop()


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="RoboRacer Sim worker for ROS 2 bridge")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--viewer", action="store_true", default=True)
    parser.add_argument("--no-viewer", dest="viewer", action="store_false")
    parser.add_argument("--viewer-host", default="0.0.0.0")
    parser.add_argument("--viewer-port", type=int, default=8766)
    parser.add_argument("--track", default="flat_debug")
    parser.add_argument("--lidar", action="store_true", default=True)
    parser.add_argument("--no-lidar", dest="lidar", action="store_false")
    parser.add_argument("--lidar-preset", default="f1tenth", choices=["f1tenth", "sick_tim5xx"])
    parser.add_argument("--camera", action="store_true", default=True)
    parser.add_argument("--no-camera", dest="camera", action="store_false")
    parser.add_argument("--camera-width", type=int, default=320)
    parser.add_argument("--camera-height", type=int, default=180)
    parser.add_argument("--camera-fps", type=float, default=20.0)
    parser.add_argument(
        "--stereo",
        action="store_true",
        default=False,
        help="ZED X mode: render left + right images and left metric depth",
    )
    parser.add_argument("--stereo-baseline", type=float, default=0.12)
    parser.add_argument(
        "--stereo-views",
        default="left,right,depth",
        help="Comma list of views to render in ZED mode (left, right, depth; empty = none)",
    )
    parser.add_argument(
        "--camera-fovy", type=float, default=0.0, help="Vertical FOV override in degrees (0 = model)"
    )
    parser.add_argument("--auto-reset", action="store_true", default=False)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args(argv)

    # MuJoCo locks in its GL backend on first import; default to headless EGL on
    # Linux so Docker/X11 forwarding never triggers a fatal GLX BadAccess error.
    if sys.platform.startswith("linux"):
        os.environ.setdefault("MUJOCO_GL", "egl")

    # Persistent JAX compilation cache (~/.cache/roboracer_sim/jax, the
    # roboracer_cache Docker volume): only the first launch per track and
    # settings compiles; later launches load the programs from disk.
    try:
        from roboracer_sim.jax_cache import enable_compilation_cache

        folder = enable_compilation_cache()
        print(f"[sim_worker] JAX compilation cache: {folder or 'off'}", flush=True)
    except ImportError:  # older roboracer_sim without the helper
        pass

    from roboracer_sim.replay.teleop import resolve_track

    track_id = resolve_track(args.track)
    server = SimServer(args.host, args.port)
    if args.viewer:
        _run_with_viewer(args, track_id, server)
    else:
        _run_headless(args, track_id, server)


if __name__ == "__main__":
    main()
