"""ROS 2 bridge node connecting RoboRacer Sim to standard ROS 2 topics."""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from typing import Any

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Empty, Float32, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from roboracer_bridge.protocol import (
    quat_wxyz_to_xyzw,
    quat_xyzw_to_yaw,
    recv_frame,
    send_command,
    twist_to_ackermann,
)
from roboracer_bridge.sensor_model import (
    DelayLine,
    ImuNoiseConfig,
    ImuNoiseModel,
    OdomDriftModel,
    OdomNoiseConfig,
)
from roboracer_bridge.zed_model import tf_parts
from roboracer_bridge.zed_publisher import ZedConfig, ZedPublisher


def make_camera_info(
    stamp: TimeMsg,
    frame_id: str,
    width: int,
    height: int,
    fovy_deg: float,
) -> CameraInfo:
    """Build a pinhole ``CameraInfo`` message from vertical FOV in degrees."""
    fy = float(height) / (2.0 * math.tan(math.radians(fovy_deg) / 2.0))
    fx = fy
    cx = float(width) / 2.0
    cy = float(height) / 2.0

    info = CameraInfo()
    info.header.stamp = stamp
    info.header.frame_id = frame_id
    info.width = int(width)
    info.height = int(height)
    info.distortion_model = "plumb_bob"
    info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


class RoboRacerBridgeNode(Node):
    """Full bidirectional ROS 2 bridge for RoboRacer Sim."""

    def __init__(self) -> None:
        super().__init__("roboracer_bridge")

        self.declare_parameter("sim_host", "127.0.0.1")
        self.declare_parameter("sim_port", 18765)
        self.declare_parameter("drive_topic", "/drive")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("enable_cmd_vel", True)
        self.declare_parameter("cmd_timeout_sec", 0.5)
        self.declare_parameter("wheelbase", 0.325)

        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("imu_frame", "imu_link")
        self.declare_parameter("enable_lidar", False)
        self.declare_parameter("lidar_preset", "f1tenth")  # read by the launch file
        self.declare_parameter("lidar_frame", "laser")
        self.declare_parameter("camera_link_frame", "zed_camera_link")
        self.declare_parameter("camera_optical_frame", "zed_camera_optical_frame")


        self.declare_parameter("publish_tf", True)
        self.declare_parameter("publish_clock", False)

        # Sensor imperfections (see sensor_model.py). /ground_truth/odom stays exact.
        self.declare_parameter("enable_sensor_noise", False)
        self.declare_parameter("noise_seed", 0)  # same seed => same biases each run; -1 => random
        self.declare_parameter("ground_truth_frame", "map")
        odom_defaults = OdomNoiseConfig()
        imu_defaults = ImuNoiseConfig()
        self.declare_parameter("odom_linear_noise_std", odom_defaults.linear_noise_std)
        self.declare_parameter("odom_speed_scale_error", odom_defaults.speed_scale_error)
        self.declare_parameter("odom_yaw_rate_noise_std", odom_defaults.yaw_rate_noise_std)
        self.declare_parameter("odom_yaw_rate_bias", odom_defaults.yaw_rate_bias)
        self.declare_parameter("imu_gyro_noise_std", imu_defaults.gyro_noise_std)
        self.declare_parameter("imu_gyro_bias_std", imu_defaults.gyro_bias_std)
        self.declare_parameter("imu_accel_noise_std", imu_defaults.accel_noise_std)
        self.declare_parameter("imu_accel_bias_std", imu_defaults.accel_bias_std)
        self.declare_parameter("imu_orientation_noise_std", imu_defaults.orientation_noise_std)

        # Latency, in seconds of wall time: commands reach the sim late and
        # sensor messages are published late (stamped when they were captured).
        # odom -> base_link from /odom (off when an EKF owns it, e.g. arcus_localization)
        self.declare_parameter("publish_odom_tf", True)
        # map -> odom for running without a localization stack: fixed (the odom frame is the
        # sim world), so the drift of /odom shows in map -> base_link too. Only while the
        # bridge also owns odom -> base_link; leave it off when RTAB-Map, a particle filter
        # or the ZED owns map -> odom.
        self.declare_parameter("publish_map_tf", False)
        # The robot URDF (arcus_description) has base_link -> imu_link and the camera mount:
        # robot_state_publisher publishes them, not the bridge.
        self.declare_parameter("mounts_from_description", False)
        self.declare_parameter("cmd_delay_sec", 0.0)
        self.declare_parameter("sensor_delay_sec", 0.0)

        # ZED X emulation: zed-ros2-wrapper topics (needs the worker's --stereo frames).
        zed_defaults = ZedConfig()
        self.declare_parameter("zed_enable", False)
        for name, default in vars(zed_defaults).items():
            if name in ("base_frame", "odom_frame", "odom_in_world"):
                continue  # shared with the bridge's own frames, or set by the bridge
            self.declare_parameter(f"zed_{name}", default)
        # ZED visual-inertial odometry drift (used when enable_sensor_noise is on)
        self.declare_parameter("zed_vio_linear_noise_std", 0.01)
        self.declare_parameter("zed_vio_speed_scale_error", 0.005)
        self.declare_parameter("zed_vio_yaw_rate_noise_std", 0.005)
        self.declare_parameter("zed_vio_yaw_rate_bias", 0.001)

        self._sim_host = str(self.get_parameter("sim_host").value)
        self._sim_port = int(self.get_parameter("sim_port").value)
        self._cmd_timeout = float(self.get_parameter("cmd_timeout_sec").value)
        self._wheelbase = float(self.get_parameter("wheelbase").value)
        self._publish_tf = bool(self.get_parameter("publish_tf").value)
        self._publish_clock = bool(self.get_parameter("publish_clock").value)
        self._publish_odom_tf = bool(self.get_parameter("publish_odom_tf").value)
        self._publish_map_tf = bool(self.get_parameter("publish_map_tf").value)
        self._map_frame = "map"
        self._mounts_from_description = bool(self.get_parameter("mounts_from_description").value)

        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._imu_frame = str(self.get_parameter("imu_frame").value)
        self._lidar_frame = str(self.get_parameter("lidar_frame").value)
        self._camera_link_frame = str(self.get_parameter("camera_link_frame").value)
        self._camera_optical_frame = str(self.get_parameter("camera_optical_frame").value)
        self._ground_truth_frame = str(self.get_parameter("ground_truth_frame").value)

        self._noise_enabled = bool(self.get_parameter("enable_sensor_noise").value)
        self._odom_model: OdomDriftModel | None = None
        self._imu_model: ImuNoiseModel | None = None
        if self._noise_enabled:
            seed = int(self.get_parameter("noise_seed").value)
            rng = np.random.default_rng(None if seed < 0 else seed)

            def param(name: str) -> float:
                return float(self.get_parameter(name).value)

            self._odom_model = OdomDriftModel(
                OdomNoiseConfig(
                    linear_noise_std=param("odom_linear_noise_std"),
                    speed_scale_error=param("odom_speed_scale_error"),
                    yaw_rate_noise_std=param("odom_yaw_rate_noise_std"),
                    yaw_rate_bias=param("odom_yaw_rate_bias"),
                ),
                rng,
            )
            self._imu_model = ImuNoiseModel(
                ImuNoiseConfig(
                    gyro_noise_std=param("imu_gyro_noise_std"),
                    gyro_bias_std=param("imu_gyro_bias_std"),
                    accel_noise_std=param("imu_accel_noise_std"),
                    accel_bias_std=param("imu_accel_bias_std"),
                    orientation_noise_std=param("imu_orientation_noise_std"),
                ),
                rng,
            )

        cmd_delay = float(self.get_parameter("cmd_delay_sec").value)
        sensor_delay = float(self.get_parameter("sensor_delay_sec").value)
        self._cmd_delay = DelayLine(cmd_delay, "roboracer-cmd-delay")
        self._sensor_delay = DelayLine(sensor_delay, "roboracer-sensor-delay")
        for line in (self._cmd_delay, self._sensor_delay):
            line.on_error = lambda exc: self.get_logger().error(f"Delayed callback failed: {exc}")

        self._zed_enabled = bool(self.get_parameter("zed_enable").value)
        zed_cfg = None
        if self._zed_enabled:
            zed_cfg = ZedConfig(
                base_frame=self._base_frame,
                odom_frame=self._odom_frame,
                **{
                    name: type(default)(self.get_parameter(f"zed_{name}").value)
                    for name, default in vars(ZedConfig()).items()
                    if name not in ("base_frame", "odom_frame", "odom_in_world")
                },
            )
            # The bridge's odom (odom -> base_link from /odom) is the sim world: put the
            # ZED's odom there too, so path_odom lines up with path_map and the car.
            zed_cfg.odom_in_world = (
                not zed_cfg.publish_tf and bool(self.get_parameter("publish_odom_tf").value)
            )
        # The ZED owns odom -> camera_link when its TF is on: the bridge must not
        # also publish odom -> base_link (two parents for one tree).
        self._zed_owns_odom_tf = zed_cfg is not None and zed_cfg.publish_tf
        if zed_cfg is not None:
            # The ZED map starts at the car's first pose, so ground truth (sim world
            # coordinates) gets its own frame; world -> map is published on the first frame.
            self._ground_truth_frame = zed_cfg.world_frame
            self._map_frame = zed_cfg.map_frame
        if self._publish_map_tf and not (self._publish_odom_tf and not self._zed_owns_odom_tf):
            self.get_logger().warn(
                "publish_map_tf ignored: the bridge does not own odom -> base_link here"
            )
            self._publish_map_tf = False

        sensor_qos = QoSPresetProfiles.SENSOR_DATA.value

        # Publishers
        self._odom_pub = self.create_publisher(Odometry, "/odom", 20)
        self._ground_truth_pub = self.create_publisher(Odometry, "/ground_truth/odom", 20)
        self._imu_pub = self.create_publisher(Imu, "/imu/data", sensor_qos)
        self._lidar_enabled = bool(self.get_parameter("enable_lidar").value)
        self._scan_pub = (
            self.create_publisher(LaserScan, "/scan", sensor_qos) if self._lidar_enabled else None
        )
        # Legacy mono camera topics (replaced by /zed/zed_node/* in ZED mode)
        self._rgb_pub = self._rgb_info_pub = self._depth_pub = self._depth_info_pub = None
        if not self._zed_enabled:
            self._rgb_pub = self.create_publisher(Image, "/camera/rgb/image_raw", sensor_qos)
            self._rgb_info_pub = self.create_publisher(
                CameraInfo, "/camera/rgb/camera_info", sensor_qos
            )
            self._depth_pub = self.create_publisher(
                Image, "/camera/depth/image_rect_raw", sensor_qos
            )
            self._depth_info_pub = self.create_publisher(
                CameraInfo, "/camera/depth/camera_info", sensor_qos
            )
        self._joint_pub = self.create_publisher(JointState, "/joint_states", 20)
        self._telemetry_pub = self.create_publisher(String, "/roboracer/telemetry", 20)
        self._speed_pub = self.create_publisher(Float32, "/roboracer/speed", 20)
        self._clock_pub = (
            self.create_publisher(Clock, "/clock", 20) if self._publish_clock else None
        )

        self._tf_broadcaster = TransformBroadcaster(self) if self._publish_tf else None
        self._static_tf_broadcaster = (
            StaticTransformBroadcaster(self) if self._publish_tf else None
        )
        # Sensor mounts come from the sim's car model (vehicle.xml) with the first
        # frame; the static TFs are published then.
        self._mounts: dict[str, Any] | None = None

        self._zed: ZedPublisher | None = None
        if zed_cfg is not None:
            vio = imu = None
            if self._noise_enabled:
                seed = int(self.get_parameter("noise_seed").value)
                zrng = np.random.default_rng(None if seed < 0 else seed + 1)
                vio = OdomDriftModel(
                    OdomNoiseConfig(
                        linear_noise_std=float(self.get_parameter("zed_vio_linear_noise_std").value),
                        speed_scale_error=float(self.get_parameter("zed_vio_speed_scale_error").value),
                        yaw_rate_noise_std=float(
                            self.get_parameter("zed_vio_yaw_rate_noise_std").value
                        ),
                        yaw_rate_bias=float(self.get_parameter("zed_vio_yaw_rate_bias").value),
                    ),
                    zrng,
                )
                assert self._imu_model is not None
                imu = ImuNoiseModel(self._imu_model.config, zrng)
            self._zed = ZedPublisher(
                self,
                zed_cfg,
                self._tf_broadcaster,
                self._static_tf_broadcaster,
                vio_drift=vio,
                imu_noise=imu,
            )

        # Subscriptions & Services
        drive_topic = str(self.get_parameter("drive_topic").value)
        self.create_subscription(AckermannDriveStamped, drive_topic, self._on_drive, 10)
        if bool(self.get_parameter("enable_cmd_vel").value):
            cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
            self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self._on_initial_pose, 10
        )
        self.create_subscription(Empty, "/roboracer/reset", self._on_reset_msg, 10)
        self.create_service(Trigger, "/roboracer/reset", self._on_reset_srv)

        # TCP client state
        self._sock_lock = threading.Lock()
        self._sock: socket.socket | None = None
        self._stop_event = threading.Event()
        self._last_cmd_time = 0.0
        self._cmd_active = False

        if self._cmd_timeout > 0.0:
            self.create_timer(0.05, self._check_cmd_timeout)

        self._client_thread = threading.Thread(
            target=self._tcp_loop, name="roboracer-bridge-tcp", daemon=True
        )
        self._client_thread.start()
        self.get_logger().info(
            f"RoboRacer bridge started; connecting to sim at {self._sim_host}:{self._sim_port} "
            f"(drive topic: {drive_topic})"
        )
        self.get_logger().info(
            f"Sensor noise {'ON' if self._noise_enabled else 'OFF'} (exact pose on /ground_truth/odom); "
            f"command delay {cmd_delay * 1000:.0f} ms, sensor delay {sensor_delay * 1000:.0f} ms"
        )

    def _publish_static_transforms(self, mounts: dict[str, Any]) -> None:
        """base_link -> imu_link / laser / camera, as mounted on the sim's car model."""
        assert self._static_tf_broadcaster is not None
        now = self.get_clock().now().to_msg()
        transforms: list[TransformStamped] = []

        def make_tf(
            parent: str,
            child: str,
            xyz: list[float],
            xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
        ) -> TransformStamped:
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = parent
            tf.child_frame_id = child
            tf.transform.translation.x = float(xyz[0])
            tf.transform.translation.y = float(xyz[1])
            tf.transform.translation.z = float(xyz[2])
            tf.transform.rotation.x = xyzw[0]
            tf.transform.rotation.y = xyzw[1]
            tf.transform.rotation.z = xyzw[2]
            tf.transform.rotation.w = xyzw[3]
            return tf

        def mount(name: str) -> tuple[list[float], tuple[float, float, float, float]] | None:
            m = mounts.get(name)
            if m is None:
                return None
            return [float(v) for v in m["xyz"]], tuple(float(v) for v in m["quat_xyzw"])

        imu = mount("imu")
        if imu is not None and not self._mounts_from_description:
            transforms.append(make_tf(self._base_frame, self._imu_frame, *imu))
        lidar = mount("lidar")
        if self._lidar_enabled and lidar is not None:
            transforms.append(make_tf(self._base_frame, self._lidar_frame, *lidar))
        cam = mount("camera")
        # ZED mode publishes its own frame tree; the description has the camera mount
        if not self._zed_enabled and cam is not None and not self._mounts_from_description:
            transforms.append(make_tf(self._base_frame, self._camera_link_frame, *cam))
            # Optical frame: +Z forward, +X right, +Y down
            transforms.append(
                make_tf(
                    self._camera_link_frame,
                    self._camera_optical_frame,
                    [0.0, 0.0, 0.0],
                    (-0.5, 0.5, -0.5, 0.5),
                )
            )
        self._static_tf_broadcaster.sendTransform(transforms)

    def _send_to_sim(self, command: dict[str, Any]) -> bool:
        with self._sock_lock:
            sock = self._sock
        if sock is None:
            return False
        try:
            send_command(sock, command)
            return True
        except OSError:
            return False

    def _send_drive(self, steering: float, speed: float) -> None:
        """Send a drive command through the command delay line."""
        command = {"type": "drive", "steering": float(steering), "speed": float(speed)}
        self._cmd_delay.schedule(lambda: self._send_to_sim(command))

    def _on_drive(self, msg: AckermannDriveStamped) -> None:
        self._last_cmd_time = time.monotonic()
        self._cmd_active = True
        self._send_drive(msg.drive.steering_angle, msg.drive.speed)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd_time = time.monotonic()
        self._cmd_active = True
        steering, speed = twist_to_ackermann(
            msg.linear.x, msg.angular.z, self._wheelbase
        )
        self._send_drive(steering, speed)

    def _on_initial_pose(self, msg: PoseWithCovarianceStamped) -> None:
        pose = msg.pose.pose
        yaw = quat_xyzw_to_yaw(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
        self._send_to_sim(
            {
                "type": "place",
                "x": float(pose.position.x),
                "y": float(pose.position.y),
                "yaw": yaw,
            }
        )

    def _on_reset_msg(self, _msg: Empty) -> None:
        self._send_to_sim({"type": "reset"})

    def _on_reset_srv(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        ok = self._send_to_sim({"type": "reset"})
        response.success = ok
        response.message = "Reset sent to simulator" if ok else "Simulator not connected"
        return response

    def _check_cmd_timeout(self) -> None:
        if not self._cmd_active:
            return
        if time.monotonic() - self._last_cmd_time > self._cmd_timeout:
            self._cmd_active = False
            self._send_drive(0.0, 0.0)

    def _tcp_loop(self) -> None:
        logged_waiting = False
        while not self._stop_event.is_set():
            sock: socket.socket | None = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(2.0)
                sock.connect((self._sim_host, self._sim_port))
                sock.settimeout(None)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self._sock_lock:
                    self._sock = sock
                logged_waiting = False
                self.get_logger().info("Connected to RoboRacer Sim worker.")
                while not self._stop_event.is_set():
                    header, payload = recv_frame(sock)
                    # Stamp at capture, publish after the sensor delay.
                    stamp = self._stamp_from_header(header)
                    self._sensor_delay.schedule(
                        lambda h=header, p=payload, s=stamp: self._publish_frame_safe(h, p, s)
                    )
            except (OSError, EOFError):
                if not logged_waiting and not self._stop_event.is_set():
                    self.get_logger().info(
                        "Waiting for RoboRacer Sim worker (JAX compile: ~60 s the first time per track, ~20 s once cached)..."
                    )
                    logged_waiting = True
                time.sleep(0.5)
            finally:
                with self._sock_lock:
                    if self._sock is sock:
                        self._sock = None
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def _stamp_from_header(self, header: dict[str, Any]) -> TimeMsg:
        if self._publish_clock:
            sim_time = float(header.get("sim_time", 0.0))
            sec = int(sim_time)
            nanosec = int((sim_time - sec) * 1e9)
            stamp = TimeMsg(sec=sec, nanosec=nanosec)
            assert self._clock_pub is not None
            clock_msg = Clock()
            clock_msg.clock = stamp
            self._clock_pub.publish(clock_msg)
            return stamp
        return self.get_clock().now().to_msg()

    def _publish_frame_safe(self, header: dict[str, Any], payload: bytes, stamp: TimeMsg) -> None:
        try:
            self._publish_frame(header, payload, stamp)
        except Exception as exc:
            self.get_logger().error(f"Failed to publish frame: {exc}")

    @staticmethod
    def _make_odometry(
        stamp: TimeMsg,
        frame_id: str,
        child_frame_id: str,
        position: Any,
        orientation_xyzw: tuple[float, float, float, float],
        linear: Any,
        angular: Any,
        pose_covariance: list[float] | None = None,
        twist_covariance: list[float] | None = None,
    ) -> Odometry:
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = frame_id
        odom.child_frame_id = child_frame_id
        odom.pose.pose.position.x = float(position[0])
        odom.pose.pose.position.y = float(position[1])
        odom.pose.pose.position.z = float(position[2])
        (
            odom.pose.pose.orientation.x,
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w,
        ) = (float(v) for v in orientation_xyzw)
        odom.twist.twist.linear.x = float(linear[0])
        odom.twist.twist.linear.y = float(linear[1])
        odom.twist.twist.linear.z = float(linear[2])
        odom.twist.twist.angular.x = float(angular[0])
        odom.twist.twist.angular.y = float(angular[1])
        odom.twist.twist.angular.z = float(angular[2])
        if pose_covariance is not None:
            odom.pose.covariance = pose_covariance
        if twist_covariance is not None:
            odom.twist.covariance = twist_covariance
        return odom

    def _map_to_odom(self) -> np.ndarray | None:
        """Fixed map -> odom: no localization corrects the drift of /odom.

        /odom starts at (and re-syncs to, after a reset or placement) the true pose in sim
        world coordinates, so odom is the sim world. Without the ZED, map is the sim world too
        (identity). With it, map starts at the first camera pose (world -> map is published
        then), so this waits for that first camera frame.
        """
        if not self._publish_map_tf:
            return None
        if self._zed is None:
            return np.eye(4)
        if self._zed.poses is None or self._zed.poses.world_to_map is None:
            return None
        return self._zed.poses.world_to_map

    def _publish_frame(self, header: dict[str, Any], payload: bytes, stamp: TimeMsg) -> None:
        pos = header["position"]
        true_q = quat_wxyz_to_xyzw(header["orientation_wxyz"])
        v_body = header["linear_velocity_body"]
        w_body = header["angular_velocity_body"]
        a_body = header["linear_acceleration_body"]
        sim_time = float(header.get("sim_time", 0.0))

        mounts = header.get("sensor_mounts")
        if mounts and mounts != self._mounts:
            self._mounts = mounts
            if self._static_tf_broadcaster is not None:
                self._publish_static_transforms(mounts)
            if self._zed is not None and "camera" in mounts:
                self._zed.set_mount(mounts["camera"]["xyz"], mounts["camera"]["quat_xyzw"])
            self.get_logger().info(
                "Sensor mounts from the sim's car model: "
                + ", ".join(f"{k} {[round(v, 4) for v in m['xyz']]}" for k, m in mounts.items())
            )

        # 1. Ground truth (always exact; for measuring localization error)
        self._ground_truth_pub.publish(
            self._make_odometry(
                stamp, self._ground_truth_frame, self._base_frame, pos, true_q, v_body, w_body
            )
        )

        # 2. Odometry: drifting wheel odometry, or exact when noise is off
        if self._odom_model is not None:
            est = self._odom_model.update(sim_time, pos, true_q, v_body, w_body)
            odom_pos, odom_q = est.position, est.orientation_xyzw
            odom = self._make_odometry(
                stamp,
                self._odom_frame,
                self._base_frame,
                odom_pos,
                odom_q,
                est.linear_velocity,
                est.angular_velocity,
                est.pose_covariance,
                est.twist_covariance,
            )
        else:
            odom_pos, odom_q = pos, true_q
            odom = self._make_odometry(
                stamp, self._odom_frame, self._base_frame, pos, true_q, v_body, w_body
            )
        self._odom_pub.publish(odom)

        # 3. Dynamic TF (odom -> base_link), from the same pose as /odom
        if (
            self._tf_broadcaster is not None
            and self._publish_odom_tf
            and not self._zed_owns_odom_tf
        ):
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = float(odom_pos[0])
            tf.transform.translation.y = float(odom_pos[1])
            tf.transform.translation.z = float(odom_pos[2])
            (
                tf.transform.rotation.x,
                tf.transform.rotation.y,
                tf.transform.rotation.z,
                tf.transform.rotation.w,
            ) = (float(v) for v in odom_q)
            transforms = [tf]
            map_odom = self._map_to_odom()
            if map_odom is not None:
                mxyz, mq = tf_parts(map_odom)
                m = TransformStamped()
                m.header.stamp = stamp
                m.header.frame_id = self._map_frame
                m.child_frame_id = self._odom_frame
                m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (
                    float(v) for v in mxyz
                )
                (
                    m.transform.rotation.x,
                    m.transform.rotation.y,
                    m.transform.rotation.z,
                    m.transform.rotation.w,
                ) = (float(v) for v in mq)
                transforms.append(m)
            self._tf_broadcaster.sendTransform(transforms)

        # 4. IMU
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self._imu_frame
        if self._imu_model is not None:
            imu_est = self._imu_model.update(sim_time, pos, true_q, w_body, a_body)
            imu_q, gyro, accel = (
                imu_est.orientation_xyzw,
                imu_est.angular_velocity,
                imu_est.linear_acceleration,
            )
            imu.orientation_covariance = imu_est.orientation_covariance
            imu.angular_velocity_covariance = imu_est.angular_velocity_covariance
            imu.linear_acceleration_covariance = imu_est.linear_acceleration_covariance
        else:
            imu_q, gyro, accel = true_q, w_body, a_body
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = (
            float(v) for v in imu_q
        )
        imu.angular_velocity.x = float(gyro[0])
        imu.angular_velocity.y = float(gyro[1])
        imu.angular_velocity.z = float(gyro[2])
        imu.linear_acceleration.x = float(accel[0])
        imu.linear_acceleration.y = float(accel[1])
        imu.linear_acceleration.z = float(accel[2])
        self._imu_pub.publish(imu)

        # 4. Joint States
        joints = header.get("joints")
        if joints is not None:
            js = JointState()
            js.header.stamp = stamp
            js.name = list(joints["names"])
            js.position = [float(p) for p in joints["positions"]]
            js.velocity = [float(v) for v in joints["velocities"]]
            self._joint_pub.publish(js)

        # 5. 2-D LiDAR
        lidar_meta = header.get("lidar")
        if lidar_meta is not None and self._scan_pub is not None:
            off = int(lidar_meta["offset"])
            length = int(lidar_meta["length"])
            ranges = np.frombuffer(payload, dtype=np.float32, count=length // 4, offset=off)
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = self._lidar_frame
            scan.angle_min = float(lidar_meta["angle_min"])
            scan.angle_max = float(lidar_meta["angle_max"])
            scan.angle_increment = float(lidar_meta["angle_increment"])
            scan.time_increment = 0.0
            scan.scan_time = float(header.get("dt", 0.02))
            scan.range_min = float(lidar_meta["range_min"])
            scan.range_max = float(lidar_meta["range_max"])
            scan.ranges = ranges.tolist()
            self._scan_pub.publish(scan)

        # 6. RGB Camera
        if self._zed is not None:
            self._zed.publish_imu(stamp, sim_time, pos, true_q, w_body, a_body)
            if header.get("zed_frame") is not None:
                self._zed.publish_camera_frame(stamp, header, payload)

        rgb_meta = header.get("rgb")
        if rgb_meta is not None and self._rgb_pub is not None:
            off = int(rgb_meta["offset"])
            length = int(rgb_meta["length"])
            w = int(rgb_meta["width"])
            h = int(rgb_meta["height"])
            img = Image()
            img.header.stamp = stamp
            img.header.frame_id = self._camera_optical_frame
            img.height = h
            img.width = w
            img.encoding = "rgb8"
            img.is_bigendian = 0
            img.step = w * 3
            img.data = payload[off : off + length]
            self._rgb_pub.publish(img)
            self._rgb_info_pub.publish(
                make_camera_info(
                    stamp, self._camera_optical_frame, w, h, float(rgb_meta["fovy"])
                )
            )

        # 7. Depth Camera
        depth_meta = header.get("depth")
        if depth_meta is not None and self._depth_pub is not None:
            off = int(depth_meta["offset"])
            length = int(depth_meta["length"])
            w = int(depth_meta["width"])
            h = int(depth_meta["height"])
            img = Image()
            img.header.stamp = stamp
            img.header.frame_id = self._camera_optical_frame
            img.height = h
            img.width = w
            img.encoding = "32FC1"
            img.is_bigendian = 0
            img.step = w * 4
            img.data = payload[off : off + length]
            self._depth_pub.publish(img)
            self._depth_info_pub.publish(
                make_camera_info(
                    stamp, self._camera_optical_frame, w, h, float(depth_meta["fovy"])
                )
            )

        # 8. Telemetry & Speed
        telemetry = header.get("telemetry")
        if telemetry is not None:
            telem_msg = String()
            telem_msg.data = json.dumps(telemetry, separators=(",", ":"))
            self._telemetry_pub.publish(telem_msg)

            speed_msg = Float32()
            speed_msg.data = float(telemetry.get("speed", 0.0))
            self._speed_pub.publish(speed_msg)

    def destroy_node(self) -> bool:
        self._stop_event.set()
        self._cmd_delay.stop()
        self._sensor_delay.stop()
        with self._sock_lock:
            if self._sock is not None:
                try:
                    self._sock.close()
                except OSError:
                    pass
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RoboRacerBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
