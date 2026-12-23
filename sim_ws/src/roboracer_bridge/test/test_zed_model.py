"""Tests for the ROS-free ZED X emulation helpers."""

import math

import numpy as np

from roboracer_bridge.zed_model import (
    Intrinsics,
    ZedFrames,
    ZedPoseState,
    camera_info_fields,
    camera_link_from_lens_midpoint,
    depth_to_points,
    inv_tf,
    make_tf,
    mat_to_quat,
    pack_xyz_bgra,
    quat_to_mat,
    rgb_to_bgra,
    sample_grid,
    zed_depth,
)


def test_frame_names_match_wrapper():
    f = ZedFrames("zed")
    assert f.camera_link == "zed_camera_link"
    assert f.left_optical == "zed_left_camera_frame_optical"
    assert f.right == "zed_right_camera_frame"
    assert f.imu == "zed_imu_link"


def test_camera_link_offset_from_lens_midpoint():
    link = camera_link_from_lens_midpoint([0.171605, 0.0, 0.059929])
    assert np.allclose(link, [0.159405, 0.0, 0.043929])


def test_camera_info_right_projection():
    intr = Intrinsics.from_fovy(960, 600, 70.0)
    left = camera_info_fields(intr)
    right = camera_info_fields(intr, 0.12, right=True)
    assert left["distortion_model"] == "plumb_bob" and left["d"] == [0.0] * 5
    assert left["p"][3] == 0.0
    assert math.isclose(right["p"][3], -intr.fx * 0.12)
    assert math.isclose(intr.fy, 300 / math.tan(math.radians(35)))


def test_depth_conventions():
    d = np.array([[0.005, 1.0, 20.0, np.nan]], dtype=np.float32)
    z = zed_depth(d, 0.01, 15.0)
    assert z[0, 0] == -np.inf and z[0, 1] == 1.0 and z[0, 2] == np.inf and np.isnan(z[0, 3])


def test_points_in_ros_axes():
    intr = Intrinsics(4, 2, 2.0, 2.0, 2.0, 1.0)
    depth = np.full((2, 4), 3.0, dtype=np.float32)
    depth[0, 0] = np.inf
    u, v = np.arange(4), np.arange(2)
    pts = depth_to_points(depth, intr, u, v)
    assert np.all(np.isnan(pts[0, 0]))
    # pixel right of centre -> negative y (right); pixel above centre -> positive z (up)
    x, y, z = pts[0, 3]
    assert x == 3.0 and y < 0 and z > 0


def test_cloud_packing_is_xyzbgra():
    pts = np.array([[[1.0, 2.0, 3.0]]], dtype=np.float32)
    bgra = rgb_to_bgra(np.array([[[10, 20, 30]]], dtype=np.uint8))
    raw = pack_xyz_bgra(pts, bgra)
    assert len(raw) == 16
    assert np.allclose(np.frombuffer(raw[:12], dtype=np.float32), [1, 2, 3])
    assert raw[12:] == bytes([30, 20, 10, 255])  # B, G, R, A


def test_sample_grid_bounds():
    u, v = sample_grid(960, 600, 448, 256)
    assert len(u) == 448 and len(v) == 256 and u.max() < 960 and v.max() < 600


def test_quat_roundtrip():
    q = (0.1, -0.2, 0.3, 0.927)
    n = math.sqrt(sum(c * c for c in q))
    q = tuple(c / n for c in q)
    q2 = mat_to_quat(quat_to_mat(q))
    assert np.allclose(q, q2) or np.allclose(q, [-c for c in q2])


def test_map_starts_at_first_camera_pose_and_odom_drift_goes_to_map_tf():
    mount = make_tf([0.16, 0.0, 0.04], (0, 0, 0, 1))
    state = ZedPoseState(mount)
    yaw = 0.7
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    start = make_tf([5.0, -3.0, 1.0], q)
    map_cam, odom_cam, map_odom = state.update(start)
    assert np.allclose(map_cam, np.eye(4), atol=1e-9)
    assert np.allclose(map_odom, np.eye(4))

    moved = make_tf([6.0, -2.0, 1.2], q)
    drifted = make_tf([6.1, -2.0, 1.2], q)
    map_cam, odom_cam, map_odom = state.update(moved, drifted)
    assert np.allclose(map_odom @ odom_cam, map_cam)
    assert not np.allclose(map_cam, odom_cam)
    assert np.allclose(inv_tf(inv_tf(map_odom)), map_odom)


def test_rate_gate_keeps_average_rate_on_coarse_ticks():
    from roboracer_bridge.zed_model import RateGate

    gate = RateGate(15.0)
    fired = sum(gate.due(i * 0.02) for i in range(1, 501))  # 10 s of 50 Hz ticks
    assert 148 <= fired <= 152
    gate10 = RateGate(10.0)
    ticks = [i / 15.0 for i in range(150)]  # 10 s of 15 Hz frames
    assert 98 <= sum(gate10.due(t) for t in ticks) <= 101


def test_render_views_only_what_streams_need():
    from roboracer_bridge.zed_model import render_views

    assert render_views(True, True, True, True) == ["left", "right", "depth"]
    assert render_views(False, False, False, True) == ["left", "depth"]  # cloud: depth + colours
    assert render_views(False, True, False, False) == ["right"]
    assert render_views(False, False, True, False) == ["depth"]
    assert render_views(False, False, False, False) == []  # pose/odom/IMU only


def test_camera_link_offset_follows_camera_tilt():
    # Camera pitched down 30 deg (ROS body frame: +pitch = nose down): the
    # lens-to-link offset is in camera axes, so it tilts with the camera.
    pitch = math.radians(30)
    q = (0.0, math.sin(pitch / 2), 0.0, math.cos(pitch / 2))
    mid = np.array([0.171605, 0.0, 0.059929])
    link = camera_link_from_lens_midpoint(mid, q)
    expected = mid - quat_to_mat(q) @ np.array([0.0122, 0.0, 0.016])
    assert np.allclose(link, expected)
    assert np.isclose(np.linalg.norm(link - mid), math.hypot(0.0122, 0.016))


def test_initialpose_moves_chassis_ahead_of_rear_axle():
    from roboracer_bridge.sim_worker import chassis_place

    # base_link 0.1625 m behind the chassis origin; car facing +y.
    x, y, yaw = chassis_place((1.0, 2.0, math.pi / 2), (-0.1625, 0.0, 0.0))
    assert abs(x - 1.0) < 1e-9 and abs(y - 2.1625) < 1e-9 and yaw == math.pi / 2
