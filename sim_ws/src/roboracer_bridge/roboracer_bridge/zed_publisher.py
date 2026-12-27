"""Publishes sim frames as zed-ros2-wrapper topics (``/<camera_name>/<node_name>/...``).

Topic names, encodings, frame IDs and QoS follow stereolabs/zed-ros2-wrapper
(zed_components/src/zed_camera/src). Defaults mirror its common_stereo.yaml and
zedx.yaml. Geometry and formats live in zed_model.py.

Not emulated: image_transport variants (compressed, theora), raw/gray images,
disparity, confidence, depth_info, object detection, and services. The IMU is
published at the sim control rate (50 Hz), not 200 Hz.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Any

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import (
    PoseStamped,
    PoseWithCovarianceStamped,
    TransformStamped,
)
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField

from roboracer_bridge.sensor_model import ImuNoiseModel, OdomDriftModel
from roboracer_bridge.zed_model import (
    POINT_CLOUD_SIZES,
    Intrinsics,
    RateGate,
    ZedFrames,
    ZedPoseState,
    camera_info_fields,
    camera_link_from_lens_midpoint,
    camera_twist,
    depth_to_points,
    imu_transform,
    inv_tf,
    make_tf,
    mat_to_quat,
    pack_xyz_bgra,
    quat_to_mat,
    rgb_to_bgr,
    rgb_to_bgra,
    sample_grid,
    tf_parts,
    zed_depth,
    zed_static_transforms,
)

try:  # zed_msgs is optional (apt: ros-$ROS_DISTRO-zed-msgs)
    from zed_msgs.msg import PosTrackStatus
except ImportError:  # pragma: no cover - depends on the install
    PosTrackStatus = None


# The wrapper's default publisher QoS (mQos): reliable, keep last 10, volatile.
ZED_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    durability=DurabilityPolicy.VOLATILE,
)

_CLOUD_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
]


@dataclass
class ZedConfig:
    camera_name: str = "zed"
    node_name: str = "zed_node"
    base_frame: str = "base_link"
    odom_frame: str = "odom"
    map_frame: str = "map"
    world_frame: str = "world"  # sim world; world -> map is published once known
    publish_tf: bool = True  # odom -> zed_camera_link (wrapper pos_tracking.publish_tf)
    publish_map_tf: bool = True  # map -> odom (pos_tracking.publish_map_tf)
    publish_camera_tf: bool = True  # camera_link -> center -> lenses -> optical (else URDF/RSP)
    publish_mount_tf: bool = True  # base_link <-> camera_link (off when the robot URDF has the mount)
    # ~/odom and path_odom in the sim world instead of the ZED's own odom (which starts at the
    # first camera pose). Set by the bridge when it owns odom -> base_link with the ZED TF off:
    # its odom frame is then the sim world, and the ZED's must match it or RViz draws
    # path_odom away from the car (by the car's starting pose).
    odom_in_world: bool = False
    enable_24bit_output: bool = False  # video.enable_24bit_output: bgr8 instead of bgra8
    min_depth: float = 0.01
    max_depth: float = 15.0
    # Per-stream switches (not in the wrapper): off = no topic and, in the sim,
    # no render pass. The cloud needs depth and the left image (its colours).
    publish_left: bool = True  # left/color/rect and rgb/color/rect (+ camera_info)
    publish_right: bool = True  # right/color/rect (+ camera_info)
    publish_depth: bool = True  # depth/depth_registered (+ camera_info)
    publish_point_cloud: bool = True  # point_cloud/cloud_registered
    point_cloud_freq: float = 10.0
    point_cloud_res: str = "COMPACT"  # COMPACT 448x256, REDUCED 224x128, PUB = image size
    path_pub_rate: float = 2.0
    path_max_count: int = -1


def _stamp_to_float(stamp: TimeMsg) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class ZedPublisher:
    """Turns bridge frames into ZED wrapper messages on ``node``."""

    def __init__(
        self,
        node: Node,
        cfg: ZedConfig,
        tf_broadcaster: Any | None,
        static_tf_broadcaster: Any | None,
        vio_drift: OdomDriftModel | None = None,
        imu_noise: ImuNoiseModel | None = None,
    ) -> None:
        self.node = node
        self.cfg = cfg
        self.frames = ZedFrames(cfg.camera_name)
        # Set from the sim's car model on the first frame (set_mount).
        self.base_to_camera: np.ndarray | None = None
        self.poses: ZedPoseState | None = None
        st = zed_static_transforms(self.frames)
        # camera_link -> center -> left: where the point cloud lives
        self.link_to_left = make_tf(*st[0][2:4]) @ make_tf(*st[1][2:4])
        self.vio_drift = vio_drift
        self.imu_noise = imu_noise
        self.tf = tf_broadcaster if cfg.publish_tf else None
        self.static_tf = static_tf_broadcaster

        root = f"/{cfg.camera_name}/{cfg.node_name}/"
        pub = node.create_publisher

        def image_pair(prefix: str) -> tuple[Any, list[Any]]:
            # image + the two camera_info topics the wrapper advertises:
            # <prefix>/camera_info (image_transport style) and <prefix>/image/camera_info.
            img = pub(Image, root + prefix + "/image", ZED_QOS)
            infos = [
                pub(CameraInfo, root + prefix + "/camera_info", ZED_QOS),
                pub(CameraInfo, root + prefix + "/image/camera_info", ZED_QOS),
            ]
            return img, infos

        self.rgb_pub = self.left_pub = self.right_pub = self.depth_pub = self.cloud_pub = None
        self.rgb_info_pubs: list[Any] = []
        self.left_info_pubs: list[Any] = []
        self.right_info_pubs: list[Any] = []
        self.depth_info_pubs: list[Any] = []
        if cfg.publish_left:
            self.rgb_pub, self.rgb_info_pubs = image_pair("rgb/color/rect")
            self.left_pub, self.left_info_pubs = image_pair("left/color/rect")
        if cfg.publish_right:
            self.right_pub, self.right_info_pubs = image_pair("right/color/rect")
        if cfg.publish_depth:
            self.depth_pub = pub(Image, root + "depth/depth_registered", ZED_QOS)
            self.depth_info_pubs = [
                pub(CameraInfo, root + "depth/camera_info", ZED_QOS),
                pub(CameraInfo, root + "depth/depth_registered/camera_info", ZED_QOS),
            ]
        if cfg.publish_point_cloud:
            self.cloud_pub = pub(PointCloud2, root + "point_cloud/cloud_registered", ZED_QOS)
        self.imu_pub = pub(Imu, root + "imu/data", ZED_QOS)
        self.odom_pub = pub(Odometry, root + "odom", ZED_QOS)
        self.pose_pub = pub(PoseStamped, root + "pose", ZED_QOS)
        self.pose_cov_pub = pub(PoseWithCovarianceStamped, root + "pose_with_covariance", ZED_QOS)
        self.path_map_pub = pub(Path, root + "path_map", ZED_QOS)
        self.path_odom_pub = pub(Path, root + "path_odom", ZED_QOS)
        self.pose_status_pub = self.odom_status_pub = None
        if PosTrackStatus is not None:
            self.pose_status_pub = pub(PosTrackStatus, root + "pose/status", ZED_QOS)
            self.odom_status_pub = pub(PosTrackStatus, root + "odom/status", ZED_QOS)
        else:
            node.get_logger().warn(
                "zed_msgs not installed: ~/pose/status and ~/odom/status are not published "
                "(apt install ros-$ROS_DISTRO-zed-msgs)"
            )

        maxlen = cfg.path_max_count if cfg.path_max_count > 0 else None
        self.path_map: deque[PoseStamped] = deque(maxlen=maxlen)
        self.path_odom: deque[PoseStamped] = deque(maxlen=maxlen)
        self._path_gate = RateGate(cfg.path_pub_rate)
        self._cloud_gate = RateGate(cfg.point_cloud_freq)
        self._world_tf_sent = False

        streams = [
            ("left", cfg.publish_left),
            ("right", cfg.publish_right),
            ("depth", cfg.publish_depth),
            ("point_cloud", cfg.publish_point_cloud),
        ]
        node.get_logger().info(
            f"ZED X emulation on {root} (streams: "
            f"{', '.join(n for n, on in streams if on) or 'none, pose only'}; "
            f"TF {'odom->' + self.frames.camera_link if self.tf else 'off'})"
        )

    # ------------------------------------------------------------ helpers

    def _tf_msg(
        self, stamp: TimeMsg, parent: str, child: str, xyz: Any, q: Any
    ) -> TransformStamped:
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
            float(v) for v in xyz
        )
        (
            t.transform.rotation.x,
            t.transform.rotation.y,
            t.transform.rotation.z,
            t.transform.rotation.w,
        ) = (float(v) for v in q)
        return t

    def set_mount(self, lens_midpoint_xyz: Any, quat_xyzw: Any) -> None:
        """Place the camera on the robot: the ``zed`` camera of the sim's car model
        (lens midpoint, ROS body orientation in base_link). Sends the static TFs."""
        q = tuple(float(v) for v in quat_xyzw)
        t = make_tf(camera_link_from_lens_midpoint(lens_midpoint_xyz, q), q)
        if self.base_to_camera is not None and np.allclose(t, self.base_to_camera):
            return
        self.base_to_camera = t
        self.poses = ZedPoseState(t)  # the map frame restarts at the next camera pose
        self._send_static_tfs()

    def _send_static_tfs(self) -> None:
        if self.static_tf is None or self.base_to_camera is None:
            return
        now = self.node.get_clock().now().to_msg()
        tfs = []
        if self.cfg.publish_camera_tf:
            tfs += [self._tf_msg(now, *t) for t in zed_static_transforms(self.frames)]
        tfs.append(self._tf_msg(now, *imu_transform(self.frames)))
        # Hang the robot off the camera when the camera owns odom -> camera_link,
        # as on a robot whose URDF is rooted at the ZED; otherwise base -> camera.
        xyz, q = tf_parts(self.base_to_camera)
        if not self.cfg.publish_mount_tf:
            pass  # robot_state_publisher (arcus_description) has base_link -> camera_link
        elif self.tf is not None:
            ixyz, iq = tf_parts(inv_tf(self.base_to_camera))
            tfs.append(self._tf_msg(now, self.frames.camera_link, self.cfg.base_frame, ixyz, iq))
        else:
            tfs.append(self._tf_msg(now, self.cfg.base_frame, self.frames.camera_link, xyz, q))
        self.static_tf.sendTransform(tfs)

    def _image(self, stamp: TimeMsg, frame: str, rgb: np.ndarray) -> Image:
        if self.cfg.enable_24bit_output:
            data, enc, ch = rgb_to_bgr(rgb), "bgr8", 3
        else:
            data, enc, ch = rgb_to_bgra(rgb), "bgra8", 4
        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = frame
        img.height, img.width = int(rgb.shape[0]), int(rgb.shape[1])
        img.encoding = enc
        img.is_bigendian = 0
        img.step = img.width * ch
        img.data = data.tobytes()
        return img

    @staticmethod
    def _info(stamp: TimeMsg, frame: str, fields: dict) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = frame
        for k, v in fields.items():
            setattr(info, k, v)
        return info

    @staticmethod
    def _cloud(stamp: TimeMsg, frame: str, w: int, h: int, data: bytes) -> PointCloud2:
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.height, msg.width = int(h), int(w)
        msg.fields = _CLOUD_FIELDS
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * int(w)
        msg.is_dense = False
        msg.data = data
        return msg

    def _pose_msg(self, stamp: TimeMsg, frame: str, t: np.ndarray) -> PoseStamped:
        p = PoseStamped()
        p.header.stamp = stamp
        p.header.frame_id = frame
        xyz, q = tf_parts(t)
        p.pose.position.x, p.pose.position.y, p.pose.position.z = (float(v) for v in xyz)
        p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = q
        return p

    @staticmethod
    def _status() -> Any:
        s = PosTrackStatus()
        s.odometry_status = PosTrackStatus.OK
        s.spatial_memory_status = PosTrackStatus.MAP_UPDATE
        s.pose_confidence = 100
        s.tracking_fusion_status = PosTrackStatus.FUSION_VISUAL_INERTIAL
        s.motion_prior_status = PosTrackStatus.MOTION_PRIOR_OFF
        s.status = 1  # deprecated sl::POSITIONAL_TRACKING_STATE::OK
        return s

    # ------------------------------------------------------------ per frame

    def publish_imu(
        self,
        stamp: TimeMsg,
        sim_time: float,
        pos: Any,
        q_true: Any,
        w_body: Any,
        a_body: Any,
    ) -> None:
        if self.poses is None or self.base_to_camera is None:
            return  # camera not placed yet (first frame)
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.frames.imu
        if self.imu_noise is not None:
            est = self.imu_noise.update(sim_time, pos, q_true, w_body, a_body)
            q, gyro, accel = est.orientation_xyzw, est.angular_velocity, est.linear_acceleration
            imu.orientation_covariance = est.orientation_covariance
            imu.angular_velocity_covariance = est.angular_velocity_covariance
            imu.linear_acceleration_covariance = est.linear_acceleration_covariance
        else:
            q, gyro, accel = q_true, w_body, a_body
        # The IMU frame is aligned with the camera (zed_imu_link), so express the
        # base readings in camera axes (lever arm ignored). Orientation in the
        # (gravity-aligned) map frame, like the ZED's fused IMU pose.
        r_cam = self.base_to_camera[:3, :3]
        gyro = r_cam.T @ np.asarray(gyro, dtype=np.float64)
        accel = r_cam.T @ np.asarray(accel, dtype=np.float64)
        r = quat_to_mat(q) @ r_cam
        if self.poses.world_to_map is not None:
            r = self.poses.world_to_map[:3, :3] @ r
        q = mat_to_quat(r)
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = (
            float(v) for v in q
        )
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = (
            float(v) for v in gyro
        )
        (
            imu.linear_acceleration.x,
            imu.linear_acceleration.y,
            imu.linear_acceleration.z,
        ) = (float(v) for v in accel)
        self.imu_pub.publish(imu)

    def publish_camera_frame(
        self,
        stamp: TimeMsg,
        header: dict[str, Any],
        payload: bytes,
    ) -> None:
        """Images, depth, cloud, odom/pose/paths/TF for one camera frame."""
        zf = header.get("zed_frame")
        if zf is None or self.poses is None or self.base_to_camera is None:
            return
        lm, rm, dm = header.get("rgb"), header.get("rgb_right"), header.get("depth")
        sim_time = float(header.get("sim_time", 0.0))
        t_now = sim_time if sim_time > 0 else _stamp_to_float(stamp)

        def buf(meta: dict, dtype: Any, ch: int) -> np.ndarray:
            n = int(meta["length"]) // np.dtype(dtype).itemsize
            a = np.frombuffer(payload, dtype=dtype, count=n, offset=int(meta["offset"]))
            shape = (int(meta["height"]), int(meta["width"])) + ((ch,) if ch > 1 else ())
            return a.reshape(shape)

        left = buf(lm, np.uint8, 3) if lm is not None else None
        right = buf(rm, np.uint8, 3) if rm is not None else None
        depth_raw = buf(dm, np.float32, 1) if dm is not None else None
        intr = Intrinsics.from_fovy(int(zf["width"]), int(zf["height"]), float(zf["fovy"]))
        baseline = float(zf.get("baseline", 0.12))
        f = self.frames

        # --- poses (per grab, like the ZED positional tracking)
        pos = header["position"]
        w, x, y, z = header["orientation_wxyz"]
        q_true = (x, y, z, w)
        world_base = make_tf(pos, q_true)
        world_base_odom = None
        v_base = header["linear_velocity_body"]
        w_base = header["angular_velocity_body"]
        if self.vio_drift is not None:
            est = self.vio_drift.update(sim_time, pos, q_true, v_base, w_base)
            world_base_odom = make_tf(est.position, est.orientation_xyzw)
            v_base, w_base = est.linear_velocity, est.angular_velocity
        map_cam, odom_cam, map_odom = self.poses.update(world_base, world_base_odom)
        if self.cfg.odom_in_world:
            assert self.poses.world_to_map is not None
            odom_cam = inv_tf(self.poses.world_to_map) @ odom_cam

        if not self._world_tf_sent and self.static_tf is not None:
            assert self.poses.world_to_map is not None
            wxyz, wq = tf_parts(inv_tf(self.poses.world_to_map))
            self.static_tf.sendTransform(
                self._tf_msg(stamp, self.cfg.world_frame, self.cfg.map_frame, wxyz, wq)
            )
            self._world_tf_sent = True  # the static broadcaster accumulates transforms

        v_cam, w_cam = camera_twist(v_base, w_base, self.base_to_camera)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.cfg.odom_frame
        odom.child_frame_id = f.camera_link
        odom.pose.pose = self._pose_msg(stamp, self.cfg.odom_frame, odom_cam).pose
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = (
            float(v) for v in v_cam
        )
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = (
            float(v) for v in w_cam
        )
        cov = [0.0] * 36
        for i in range(6):
            cov[i * 7] = 1e-4 if self.vio_drift is None else 1e-3
        odom.pose.covariance = cov
        self.odom_pub.publish(odom)

        pose = self._pose_msg(stamp, self.cfg.map_frame, map_cam)
        self.pose_pub.publish(pose)
        pose_cov = PoseWithCovarianceStamped()
        pose_cov.header = pose.header
        pose_cov.pose.pose = pose.pose
        pose_cov.pose.covariance = [c * 0.1 for c in cov]
        self.pose_cov_pub.publish(pose_cov)
        if self.pose_status_pub is not None:
            self.pose_status_pub.publish(self._status())
            self.odom_status_pub.publish(self._status())

        if self.tf is not None:
            oxyz, oq = tf_parts(odom_cam)
            tfs = [self._tf_msg(stamp, self.cfg.odom_frame, f.camera_link, oxyz, oq)]
            if self.cfg.publish_map_tf:
                mxyz, mq = tf_parts(map_odom)
                tfs.append(self._tf_msg(stamp, self.cfg.map_frame, self.cfg.odom_frame, mxyz, mq))
            self.tf.sendTransform(tfs)

        if self.cfg.path_pub_rate > 0 and self._path_gate.due(t_now):
            self.path_map.append(pose)
            self.path_odom.append(self._pose_msg(stamp, self.cfg.odom_frame, odom_cam))
            for pub, poses, frame in (
                (self.path_map_pub, self.path_map, self.cfg.map_frame),
                (self.path_odom_pub, self.path_odom, self.cfg.odom_frame),
            ):
                path = Path()
                path.header.stamp = stamp
                path.header.frame_id = frame
                path.poses = list(poses)
                pub.publish(path)

        # --- images
        left_info = camera_info_fields(intr)
        right_info = camera_info_fields(intr, baseline, right=True)
        if left is not None and self.left_pub is not None:
            left_img = self._image(stamp, f.left_optical, left)
            self.left_pub.publish(left_img)
            self.rgb_pub.publish(left_img)
            for p in self.left_info_pubs + self.rgb_info_pubs:
                p.publish(self._info(stamp, f.left_optical, left_info))
        if right is not None and self.right_pub is not None:
            self.right_pub.publish(self._image(stamp, f.right_optical, right))
            for p in self.right_info_pubs:
                p.publish(self._info(stamp, f.right_optical, right_info))

        if depth_raw is None:
            return
        depth = zed_depth(depth_raw, self.cfg.min_depth, self.cfg.max_depth)
        if self.depth_pub is not None:
            dimg = Image()
            dimg.header.stamp = stamp
            dimg.header.frame_id = f.left_optical
            dimg.height, dimg.width = depth.shape
            dimg.encoding = "32FC1"
            dimg.is_bigendian = 0
            dimg.step = dimg.width * 4
            dimg.data = depth.tobytes()
            self.depth_pub.publish(dimg)
            for p in self.depth_info_pubs:
                p.publish(self._info(stamp, f.left_optical, left_info))

        # --- point cloud, at point_cloud_freq
        if self.cloud_pub is None or left is None or not self._cloud_gate.due(t_now):
            return
        bgra = rgb_to_bgra(left)
        out_w, out_h = POINT_CLOUD_SIZES.get(
            self.cfg.point_cloud_res.upper(), (intr.width, intr.height)
        )
        u, v = sample_grid(intr.width, intr.height, out_w, out_h)
        pts = depth_to_points(depth, intr, u, v)
        cols = bgra[np.ix_(v, u)]
        self.cloud_pub.publish(self._cloud(stamp, f.left, out_w, out_h, pack_xyz_bgra(pts, cols)))

