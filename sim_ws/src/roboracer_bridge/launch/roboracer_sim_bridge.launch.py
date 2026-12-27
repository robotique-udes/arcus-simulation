"""Launch RoboRacer Sim worker and the ROS 2 bridge node together."""

from __future__ import annotations

import os
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

import roboracer_bridge


def _truthy(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ("true", "1", "yes")


def _yaml_params(path: str) -> dict:
    import yaml

    try:
        with open(path) as f:
            return (yaml.safe_load(f) or {}).get("roboracer_bridge", {}).get("ros__parameters", {})
    except OSError:
        return {}


def _arg_or_yaml(context, name: str, params: dict, key: str, default):
    """Launch arg if given, else the value in bridge_params.yaml, else ``default``."""
    raw = LaunchConfiguration(name).perform(context).strip()
    value = params.get(key, default) if raw == "" else raw
    if isinstance(default, bool):
        return value if isinstance(value, bool) else str(value).lower() in ("true", "1", "yes")
    return type(default)(value)


def _yaml_bool(params: dict, key: str, default: bool) -> bool:
    value = params.get(key, default)
    return value if isinstance(value, bool) else str(value).lower() in ("true", "1", "yes")


def _car_urdf(uv_bin: str, sim_dir: str, pkg_dir: str, env: dict) -> str | None:
    """Car URDF exported from the sim's MuJoCo model, cached until the model changes."""
    out_dir = os.path.expanduser("~/.cache/roboracer_sim/car_urdf")
    urdf = os.path.join(out_dir, "car.urdf")
    sources = [
        os.path.join(sim_dir, "src", "roboracer_sim", "models", "vehicle.xml"),
        os.path.join(pkg_dir, "urdf_export.py"),
    ]
    newest = max((os.path.getmtime(p) for p in sources if os.path.exists(p)), default=0.0)
    if not (os.path.exists(urdf) and os.path.getmtime(urdf) >= newest):
        cmd = [uv_bin, "run", "--directory", sim_dir, "python",
               os.path.join(pkg_dir, "urdf_export.py"), "--out-dir", out_dir]
        result = subprocess.run(cmd, env={**os.environ, **env}, capture_output=True, text=True)
        if result.returncode != 0 or not os.path.exists(urdf):
            print(f"[roboracer_sim_bridge] car URDF export failed, no robot model:\n{result.stderr[-2000:]}")
            return None
    with open(urdf) as f:
        return f.read()


def _arcus_description_launch() -> str | None:
    """arcus-3D's shared robot model (arcus_description), the one arcus-onboard runs on the car."""
    try:
        share = get_package_share_directory("arcus_description")
    except Exception:
        return None
    path = os.path.join(share, "launch", "description.launch.py")
    return path if os.path.isfile(path) else None


def _zed_xacro() -> str | None:
    try:
        share = get_package_share_directory("zed_description")
    except Exception:
        return None
    path = os.path.join(share, "urdf", "zed_descr.urdf.xacro")
    return path if os.path.isfile(path) else None


def _launch_setup(context, *_args, **_kwargs):
    pkg_share = get_package_share_directory("roboracer_bridge")
    default_params = LaunchConfiguration("params_file").perform(context).strip() or os.path.join(
        pkg_share, "config", "bridge_params.yaml"
    )
    default_params = os.path.abspath(os.path.expanduser(default_params))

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
    # These args default to "" = keep the value in bridge_params.yaml.
    params = _yaml_params(default_params)
    lidar = _arg_or_yaml(context, "lidar", params, "enable_lidar", False)
    lidar_preset = _arg_or_yaml(context, "lidar_preset", params, "lidar_preset", "f1tenth")
    sensor_noise = _arg_or_yaml(context, "sensor_noise", params, "enable_sensor_noise", False)
    cmd_delay = _arg_or_yaml(context, "cmd_delay", params, "cmd_delay_sec", 0.0)
    sensor_delay = _arg_or_yaml(context, "sensor_delay", params, "sensor_delay_sec", 0.0)
    zed_publish_tf = _arg_or_yaml(context, "zed_publish_tf", params, "zed_publish_tf", True)
    zed_publish_map_tf = _arg_or_yaml(
        context, "zed_publish_map_tf", params, "zed_publish_map_tf", True
    )

    zed = _arg_or_yaml(context, "zed", params, "zed_enable", False)
    # The car's own robot model: arcus_description publishes base_link -> imu_link, the ZED
    # mount and the ZED frames, exactly as on the car, so the bridge leaves them alone. The
    # camera then hangs below base_link, so the ZED cannot own odom -> camera_link (the
    # camera-rooted tree of the wrapper's default) nor map -> odom: odom -> base_link comes
    # from the bridge (/odom) or an EKF (arcus_localization), map -> odom from RTAB-Map.
    description = _arcus_description_launch() if _truthy(context, "robot_model") else None
    if description is not None and zed and (zed_publish_tf or zed_publish_map_tf):
        print(
            "[roboracer_sim_bridge] arcus_description: ZED odom/map TF off "
            "(odom -> base_link from the bridge or an EKF, map -> odom from RTAB-Map)"
        )
        zed_publish_tf = zed_publish_map_tf = False
    # map -> odom from the true pose when nothing else owns it. Auto (empty): on with the car's
    # model, where the ZED's map -> odom is off, as long as the bridge owns odom -> base_link.
    # rtabmap_sim.launch.py turns it off (RTAB-Map owns map -> odom).
    publish_odom_tf = _truthy(context, "publish_odom_tf")
    raw_map_tf = LaunchConfiguration("publish_map_tf").perform(context).strip().lower()
    if raw_map_tf == "":
        publish_map_tf = description is not None and publish_odom_tf
    else:
        publish_map_tf = raw_map_tf in ("true", "1", "yes")
    if zed:
        # ZED X mode: stereo pair + depth replace the mono camera.
        camera = True
        camera_width = LaunchConfiguration("zed_width").perform(context)
        camera_height = LaunchConfiguration("zed_height").perform(context)
        camera_fps = LaunchConfiguration("zed_fps").perform(context)
    zed_xacro = (
        _zed_xacro() if zed and description is None and _truthy(context, "zed_urdf") else None
    )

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
    if zed:
        worker_cmd += ["--stereo", "--camera-fovy", LaunchConfiguration("zed_fovy").perform(context)]
        # Render only what the enabled ZED streams need (zed_publish_* in the YAML).
        from roboracer_bridge.zed_model import render_views

        views = render_views(
            *(_yaml_bool(params, f"zed_publish_{k}", True)
              for k in ("left", "right", "depth", "point_cloud"))
        )
        worker_cmd += ["--stereo-views", ",".join(views)]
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
                "enable_lidar": lidar,
                "enable_sensor_noise": sensor_noise,
                "cmd_delay_sec": cmd_delay,
                "sensor_delay_sec": sensor_delay,
                "zed_enable": zed,
                "zed_publish_tf": zed_publish_tf,
                "zed_publish_map_tf": zed_publish_map_tf,
                # With the URDF loaded, robot_state_publisher owns the camera's frame tree.
                "zed_publish_camera_tf": zed_xacro is None and description is None,
                "zed_publish_mount_tf": description is None,
                "mounts_from_description": description is not None,
                "publish_odom_tf": publish_odom_tf,
                "publish_map_tf": publish_map_tf,
            },
        ],
    )

    actions = [sim_process, bridge_node]
    # robot_state_publisher throttles the joint TFs to publish_frequency (default 20 Hz; even at
    # 500 Hz it still drops about a third of them), while the bridge publishes /joint_states and
    # odom -> base_link at the sim's control rate (50 Hz): RViz then drew the wheels from an
    # older car pose and they trailed the chassis. ignore_timestamp publishes on every message.
    if description is not None:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(description),
                launch_arguments={
                    "use_sim_time": "true" if publish_clock else "false",
                    "ignore_timestamp": "true",
                }.items(),
            )
        )
    elif _truthy(context, "robot_model"):
        car_urdf = _car_urdf(
            uv_bin, roboracer_sim_dir, pkg_dir, {"PYTHONPATH": worker_pythonpath, "MUJOCO_GL": "egl"}
        )
        if car_urdf is not None:
            # /robot_description + TF for the wheels, steering and suspension from /joint_states
            actions.append(
                Node(
                    package="robot_state_publisher",
                    executable="robot_state_publisher",
                    name="robot_state_publisher",
                    output="log",
                    parameters=[
                        {
                            "robot_description": car_urdf,
                            "ignore_timestamp": True,
                        }
                    ],
                )
            )
    if _truthy(context, "rviz"):
        # Without the ZED's map -> odom (arcus_description), "map" exists only once RTAB-Map runs.
        preset = "legacy.rviz"
        if zed:
            has_map = zed_publish_map_tf or publish_map_tf or _truthy(context, "map_frame")
            preset = "zed.rviz" if has_map else "zed_odom.rviz"
        rviz_config = LaunchConfiguration("rviz_config").perform(context) or os.path.join(
            pkg_share, "rviz", preset
        )
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                output="log",
            )
        )
    if zed_xacro is not None:
        # Same as zed_camera.launch.py (publish_urdf:=true): /zed/zed_state_publisher
        actions.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace="zed",
                name="zed_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": Command(
                            ["xacro ", zed_xacro, " camera_name:=zed camera_model:=zedx"]
                        )
                    }
                ],
                remappings=[("robot_description", "zed_description")],
            )
        )
    elif zed and description is None:
        print("[roboracer_sim_bridge] zed_description not found: the bridge publishes the ZED frames itself")
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value="",
                description="Bridge YAML to use instead of config/bridge_params.yaml "
                "(e.g. one per algorithm: which ZED streams, lidar, noise)",
            ),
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
            DeclareLaunchArgument(
                "lidar",
                default_value="",
                description="2-D lidar on /scan (empty = enable_lidar in bridge_params.yaml, off by default)",
            ),
            DeclareLaunchArgument(
                "lidar_preset",
                default_value="",
                description="f1tenth or sick_tim5xx (empty = lidar_preset in bridge_params.yaml)",
            ),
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
                default_value="",
                description="(empty = bridge_params.yaml) Drifting /odom and noisy /imu/data (exact pose stays on /ground_truth/odom)",
            ),
            DeclareLaunchArgument(
                "cmd_delay",
                default_value="",
                description="Seconds between a /drive command and the sim applying it (0 = off)",
            ),
            DeclareLaunchArgument(
                "sensor_delay",
                default_value="",
                description="Seconds between a sensor capture and its ROS message (0 = off)",
            ),
            DeclareLaunchArgument(
                "zed",
                default_value="",
                description="ZED X emulation: zed-ros2-wrapper topics under /zed/zed_node/ "
                "(stereo images, depth, point cloud, IMU, odom/pose)",
            ),
            DeclareLaunchArgument("zed_width", default_value="960", description="HD1200 / 2"),
            DeclareLaunchArgument("zed_height", default_value="600"),
            DeclareLaunchArgument("zed_fps", default_value="15.0"),
            DeclareLaunchArgument(
                "zed_fovy",
                default_value="0.0",
                description="Vertical FOV in degrees (0 = vehicle.xml's 70; a ZED X is ~80)",
            ),
            DeclareLaunchArgument(
                "zed_publish_tf",
                default_value="",
                description="ZED publishes odom -> zed_camera_link and map -> odom "
                "(false: the bridge keeps odom -> base_link, e.g. for an EKF)",
            ),
            DeclareLaunchArgument(
                "zed_publish_map_tf",
                default_value="",
                description="ZED publishes map -> odom (false when a SLAM node such as "
                "RTAB-Map owns it; empty = bridge_params.yaml)",
            ),
            DeclareLaunchArgument(
                "zed_urdf",
                default_value="true",
                description="Load the ZED X URDF (zed_description) in robot_state_publisher",
            ),
            DeclareLaunchArgument(
                "robot_model",
                default_value="true",
                description="Car URDF in robot_state_publisher: arcus_description (the car's model, "
                "shared with arcus-onboard) if installed, else exported from the sim model",
            ),
            DeclareLaunchArgument(
                "publish_odom_tf",
                default_value="true",
                description="Bridge publishes odom -> base_link from /odom (false when an EKF owns it)",
            ),
            DeclareLaunchArgument(
                "publish_map_tf",
                default_value="",
                description="Bridge publishes map -> odom from the true pose (perfect localization). "
                "Empty = on with arcus_description while the bridge owns odom -> base_link",
            ),
            DeclareLaunchArgument(
                "map_frame",
                default_value="false",
                description="Something (e.g. RTAB-Map) publishes map -> odom: RViz uses map as fixed frame",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Open RViz with the preset for this mode (rviz/zed.rviz or rviz/legacy.rviz)",
            ),
            DeclareLaunchArgument(
                "rviz_config", default_value="", description="Custom .rviz file (empty = preset)"
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
