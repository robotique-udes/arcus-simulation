"""RoboRacer Sim worker process (runs under uv / Python 3.13).

Steps ``roboracer_sim`` at its native control rate, accepts Ackermann and
control commands over a local TCP socket, and streams full vehicle state,
IMU, 2-D LiDAR, RGB/depth camera frames, joint states, and racing telemetry.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import threading
import time
from typing import Any

import numpy as np

from roboracer_bridge.protocol import send_frame, world_to_body_vec


def _open_rgb_renderer(model: Any, width: int, height: int) -> tuple[Any, Any] | tuple[None, None]:
    """Try creating a MuJoCo offscreen RGB renderer, returning (renderer, mj_data)."""
    import mujoco

    backends: tuple[str | None, ...] = (None,)
    if sys.platform.startswith("linux") and not os.environ.get("MUJOCO_GL"):
        backends = ("egl", "osmesa", None)

    for backend in backends:
        if backend is not None:
            os.environ["MUJOCO_GL"] = backend
        try:
            renderer = mujoco.Renderer(model, height=height, width=width)
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera="zed")
            renderer.render()
            return renderer, data
        except Exception:
            continue
    return None, None


class SimServer:
    """Manages the TCP connection and command queue for the sim loop."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self.lock = threading.Lock()
        self.steering = 0.0
        self.speed = 0.0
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
            elif cmd_type == "reset":
                self.reset_requested = True
                self.steering = 0.0
                self.speed = 0.0
            elif cmd_type == "place":
                self.place_pose = (
                    float(msg["x"]),
                    float(msg["y"]),
                    float(msg["yaw"]),
                )
                self.steering = 0.0
                self.speed = 0.0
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


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="RoboRacer Sim worker for ROS 2 bridge")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--track", default="flat_debug")
    parser.add_argument("--lidar", action="store_true", default=True)
    parser.add_argument("--no-lidar", dest="lidar", action="store_false")
    parser.add_argument("--lidar-preset", default="f1tenth", choices=["f1tenth", "sick_tim5xx"])
    parser.add_argument("--camera", action="store_true", default=True)
    parser.add_argument("--no-camera", dest="camera", action="store_false")
    parser.add_argument("--camera-width", type=int, default=320)
    parser.add_argument("--camera-height", type=int, default=180)
    parser.add_argument("--camera-fps", type=float, default=20.0)
    parser.add_argument("--auto-reset", action="store_true", default=False)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args(argv)

    import jax
    import mujoco
    from roboracer_sim import ActionConfig, EnvConfig, LidarConfig, TrackConfig, make
    from roboracer_sim.replay.depth_camera import DepthCameraConfig, open_depth_camera
    from roboracer_sim.replay.teleop import resolve_track

    track_id = resolve_track(args.track)
    config = EnvConfig(
        track=TrackConfig(track=track_id),
        action=ActionConfig(mode="physical"),
        lidar=LidarConfig(enabled=args.lidar, preset=args.lidar_preset),
    )
    print(f"[sim_worker] Compiling RoboRacer Sim on track '{track_id}'...", flush=True)
    env = make(config)
    reset_fn = jax.jit(env.reset)
    reset_at_fn = jax.jit(env.reset_at)
    step_fn = jax.jit(env.step)

    key = jax.random.PRNGKey(args.seed)
    _, state = reset_fn(key)
    # Warm-up JIT compilation of step and reset_at before opening TCP server.
    _, state, _, _, _ = step_fn(key, state, np.zeros(2, dtype=np.float32))
    _, state = reset_fn(key)

    joint_names, joint_qpos_idx, joint_qvel_idx = _joint_metadata(env.model_mujoco, env.model_ids)

    zed_cam_id = int(mujoco.mj_name2id(env.model_mujoco, mujoco.mjtObj.mjOBJ_CAMERA, "zed"))
    cam_fovy = float(env.model_mujoco.cam_fovy[zed_cam_id]) if zed_cam_id >= 0 else 70.0

    depth_cam = None
    rgb_renderer = None
    rgb_data = None
    if args.camera:
        depth_cam = open_depth_camera(
            env.model_mujoco,
            DepthCameraConfig(
                camera="zed",
                width=args.camera_width,
                height=args.camera_height,
            ),
        )
        rgb_renderer, rgb_data = _open_rgb_renderer(
            env.model_mujoco, args.camera_width, args.camera_height
        )
        print(
            f"[sim_worker] Camera: depth={'on' if depth_cam is not None else 'off'}, "
            f"rgb={'on' if rgb_renderer is not None else 'off'} "
            f"({args.camera_width}x{args.camera_height})",
            flush=True,
        )

    server = SimServer(args.host, args.port)
    server.rate = max(args.rate, 1e-3)
    server.start()
    print(f"[sim_worker] Ready and listening on {args.host}:{args.port}", flush=True)

    dt = float(env.control_timestep)
    cam_period = 1.0 / max(args.camera_fps, 1.0)
    last_cam_time = -cam_period
    sim_time = 0.0
    step_idx = 0
    prev_vel_world = np.zeros(3, dtype=np.float64)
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
                prev_vel_world = np.zeros(3, dtype=np.float64)
                deadline = time.perf_counter()

            if place is not None:
                px, py, pyaw = place
                _, state = reset_at_fn(
                    np.asarray((px, py), dtype=np.float32),
                    np.float32(pyaw),
                )
                step_idx = 0
                prev_vel_world = np.zeros(3, dtype=np.float64)
                deadline = time.perf_counter()

            if paused:
                time.sleep(0.02)
                deadline = time.perf_counter()
                continue

            action = np.asarray((steering, speed_cmd), dtype=np.float32)
            step_idx += 1
            _, state, reward, done, info = step_fn(np.int32(step_idx), state, action)
            sim_time += dt

            qpos = np.asarray(jax.device_get(state.data.qpos), dtype=np.float64)
            qvel = np.asarray(jax.device_get(state.data.qvel), dtype=np.float64)

            pos = qpos[0:3]
            quat_wxyz = qpos[3:7]
            vel_world = qvel[0:3]
            ang_vel_body = qvel[3:6]
            vel_body = world_to_body_vec(quat_wxyz, vel_world)

            accel_world = (vel_world - prev_vel_world) / dt
            prev_vel_world = vel_world.copy()
            specific_force_body = world_to_body_vec(
                quat_wxyz, accel_world + np.array([0.0, 0.0, 9.81], dtype=np.float64)
            )

            buffers: list[bytes] = []
            lidar_meta: dict[str, Any] | None = None
            if args.lidar:
                raw_scan = getattr(info, "lidar_scan", None)
                if raw_scan is not None and np.size(raw_scan) > 0:
                    scan_arr = np.ascontiguousarray(jax.device_get(raw_scan), dtype=np.float32)
                    lidar_meta = {
                        "offset": sum(len(b) for b in buffers),
                        "length": scan_arr.nbytes,
                        "num_beams": int(scan_arr.size),
                        "angle_min": -float(config.lidar.fov) / 2.0,
                        "angle_max": float(config.lidar.fov) / 2.0,
                        "angle_increment": float(config.lidar.angle_increment),
                        "range_min": 0.0,
                        "range_max": float(config.lidar.max_range),
                    }
                    buffers.append(scan_arr.tobytes())

            rgb_meta: dict[str, Any] | None = None
            depth_meta: dict[str, Any] | None = None
            if args.camera and (sim_time - last_cam_time >= cam_period - 1e-6):
                last_cam_time = sim_time
                if rgb_renderer is not None and rgb_data is not None:
                    try:
                        rgb_data.qpos[:] = qpos
                        mujoco.mj_kinematics(env.model_mujoco, rgb_data)
                        mujoco.mj_camlight(env.model_mujoco, rgb_data)
                        rgb_renderer.update_scene(rgb_data, camera="zed")
                        rgb_img = np.ascontiguousarray(rgb_renderer.render(), dtype=np.uint8)
                        rgb_meta = {
                            "offset": sum(len(b) for b in buffers),
                            "length": rgb_img.nbytes,
                            "width": int(rgb_img.shape[1]),
                            "height": int(rgb_img.shape[0]),
                            "fovy": cam_fovy,
                        }
                        buffers.append(rgb_img.tobytes())
                    except Exception:
                        pass

                if depth_cam is not None:
                    try:
                        depth_norm = depth_cam.render(qpos)
                        depth_m = np.ascontiguousarray(
                            np.asarray(depth_norm, dtype=np.float32)
                            * float(depth_cam.config.depth_max),
                            dtype=np.float32,
                        )
                        depth_meta = {
                            "offset": sum(len(b) for b in buffers),
                            "length": depth_m.nbytes,
                            "width": int(depth_m.shape[1]),
                            "height": int(depth_m.shape[0]),
                            "fovy": cam_fovy,
                        }
                        buffers.append(depth_m.tobytes())
                    except Exception:
                        pass

            header = {
                "sim_time": sim_time,
                "dt": dt,
                "step": step_idx,
                "position": [float(v) for v in pos],
                "orientation_wxyz": [float(v) for v in quat_wxyz],
                "linear_velocity_body": [float(v) for v in vel_body],
                "angular_velocity_body": [float(v) for v in ang_vel_body],
                "linear_acceleration_body": [float(v) for v in specific_force_body],
                "joints": {
                    "names": joint_names,
                    "positions": [float(qpos[i]) for i in joint_qpos_idx],
                    "velocities": [float(qvel[i]) for i in joint_qvel_idx],
                },
                "lidar": lidar_meta,
                "rgb": rgb_meta,
                "depth": depth_meta,
                "telemetry": {
                    "steering_cmd": float(steering),
                    "speed_cmd": float(speed_cmd),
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
            server.publish(header, buffers)

            if args.auto_reset and bool(np.asarray(done)):
                _, state = reset_fn(key)
                step_idx = 0
                prev_vel_world = np.zeros(3, dtype=np.float64)

            deadline += dt / rate
            sleep_for = deadline - time.perf_counter()
            if sleep_for > 0.0:
                time.sleep(sleep_for)
            elif sleep_for < -0.25:
                deadline = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        if depth_cam is not None:
            depth_cam.close()
        server.stop()


if __name__ == "__main__":
    main()
