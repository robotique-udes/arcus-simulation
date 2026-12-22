"""Launch RoboRacer Sim worker and the ROS 2 bridge node together."""

from __future__ import annotations

import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import roboracer_bridge


def _launch_setup(context, *_args, **_kwargs):
    pkg_share = get_package_share_directory("roboracer_bridge")
    default_params = os.path.join(pkg_share, "config", "bridge_params.yaml")

    pkg_dir = os.path.dirname(os.path.abspath(roboracer_bridge.__file__))
    pkg_parent = os.path.dirname(pkg_dir)
    sim_worker_script = os.path.join(pkg_dir, "sim_worker.py")

    uv_bin = shutil.which("uv") or os.path.expanduser("~/.local/bin/uv")
    roboracer_sim_dir = LaunchConfiguration("roboracer_sim_dir").perform(context)
    track = LaunchConfiguration("track").perform(context)
    port = LaunchConfiguration("port").perform(context)
    host = LaunchConfiguration("host").perform(context)
    viewer = LaunchConfiguration("viewer").perform(context).lower() in ("true", "1", "yes")
    viewer_host = LaunchConfiguration("viewer_host").perform(context)
    viewer_port = LaunchConfiguration("viewer_port").perform(context)
    lidar = LaunchConfiguration("lidar").perform(context).lower() in ("true", "1", "yes")
    lidar_preset = LaunchConfiguration("lidar_preset").perform(context)
    camera = LaunchConfiguration("camera").perform(context).lower() in ("true", "1", "yes")
    camera_width = LaunchConfiguration("camera_width").perform(context)
    camera_height = LaunchConfiguration("camera_height").perform(context)
    camera_fps = LaunchConfiguration("camera_fps").perform(context)
    auto_reset = LaunchConfiguration("auto_reset").perform(context).lower() in ("true", "1", "yes")
    rate = LaunchConfiguration("rate").perform(context)
    drive_topic = LaunchConfiguration("drive_topic").perform(context)
    publish_clock = LaunchConfiguration("publish_clock").perform(context).lower() in (
        "true",
        "1",
        "yes",
    )
    sensor_noise = LaunchConfiguration("sensor_noise").perform(context).lower() in (
        "false",
        "1",
        "yes",
    )
    cmd_delay = float(LaunchConfiguration("cmd_delay").perform(context))
    sensor_delay = float(LaunchConfiguration("sensor_delay").perform(context))

    worker_cmd = [
        uv_bin,
        "run",
        "--directory",
        roboracer_sim_dir,
        "python",
        sim_worker_script,
        "--host",
        host,
        "--port",
        port,
        "--viewer" if viewer else "--no-viewer",
        "--viewer-host",
        viewer_host,
        "--viewer-port",
        viewer_port,
        "--track",
        track,
        "--lidar" if lidar else "--no-lidar",
        "--lidar-preset",
        lidar_preset,
        "--camera" if camera else "--no-camera",
        "--camera-width",
        camera_width,
        "--camera-height",
        camera_height,
        "--camera-fps",
        camera_fps,
        "--rate",
        rate,
    ]
    if auto_reset:
        worker_cmd.append("--auto-reset")

    existing_pythonpath = os.environ.get("PYTHONPATH", "")
    worker_pythonpath = (
        f"{pkg_parent}:{existing_pythonpath}" if existing_pythonpath else pkg_parent
    )

    sim_process = ExecuteProcess(
        cmd=worker_cmd,
        additional_env={
            "PYTHONPATH": worker_pythonpath,
            "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl"),
        },
        output="screen",
    )

    bridge_node = Node(
        package="roboracer_bridge",
        executable="bridge_node",
        name="roboracer_bridge",
        output="screen",
        parameters=[
            default_params,
            {
                "sim_host": host,
                "sim_port": int(port),
                "drive_topic": drive_topic,
                "publish_clock": publish_clock,
                "enable_sensor_noise": sensor_noise,
                "cmd_delay_sec": cmd_delay,
                "sensor_delay_sec": sensor_delay,
            },
        ],
    )

    return [sim_process, bridge_node]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "track",
                default_value="flat_debug",
                description="Track ID or path (e.g. flat_debug, bristol_motor_speedway, red_bull_ring, spa_francorchamps, offroad_3d)",
            ),
            DeclareLaunchArgument(
                "roboracer_sim_dir",
                default_value="/sim_ws/src/roboracer_sim",
                description="Path to the roboracer_sim repository with uv environment",
            ),
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="18765"),
            DeclareLaunchArgument("viewer", default_value="true"),
            DeclareLaunchArgument("viewer_host", default_value="0.0.0.0"),
            DeclareLaunchArgument("viewer_port", default_value="8766"),
            DeclareLaunchArgument("lidar", default_value="true"),
            DeclareLaunchArgument("lidar_preset", default_value="f1tenth"),
            DeclareLaunchArgument("camera", default_value="true"),
            DeclareLaunchArgument("camera_width", default_value="320"),
            DeclareLaunchArgument("camera_height", default_value="180"),
            DeclareLaunchArgument("camera_fps", default_value="20.0"),
            DeclareLaunchArgument("auto_reset", default_value="false"),
            DeclareLaunchArgument("rate", default_value="1.0"),
            DeclareLaunchArgument("drive_topic", default_value="/drive"),
            DeclareLaunchArgument("publish_clock", default_value="false"),
            DeclareLaunchArgument(
                "sensor_noise",
                default_value="false",
                description="Drifting /odom and noisy /imu/data (exact pose stays on /ground_truth/odom)",
            ),
            DeclareLaunchArgument(
                "cmd_delay",
                default_value="0.0",
                description="Seconds between a /drive command and the sim applying it (0 = off)",
            ),
            DeclareLaunchArgument(
                "sensor_delay",
                default_value="0.0",
                description="Seconds between a sensor capture and its ROS message (0 = off)",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
