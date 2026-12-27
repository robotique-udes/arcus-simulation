"""RTAB-Map on the simulated ZED X, with the car's localization stack.

Starts the sim and bridge (roboracer_sim_bridge.launch.py) in ZED mode, then arcus-3D's
arcus_localization, the same launch the real car runs (arcus-onboard): an EKF on the wheel
odometry, IMU and ZED orientation owns odom -> base_link, and RTAB-Map on the RGB-D stream
owns map -> odom. With arcus_description, the TF tree is the car's.

Without arcus_localization installed, the older setup runs instead: odometry is the emulated
ZED VIO (/zed/zed_node/odom, odom -> zed_camera_link), and RTAB-Map publishes map -> odom.

Sensor noise is on by default, so the ZED odometry drifts and loop closure has something to
correct. Compare RTAB-Map's map -> base_link with /ground_truth/odom (frame "world"; the
static world -> map TF puts both in one tree).

  ros2 launch roboracer_bridge rtabmap_sim.launch.py track:=red_bull_ring
  ros2 launch roboracer_bridge rtabmap_sim.launch.py localization:=true   # reuse the saved map

Every roboracer_sim_bridge.launch.py argument (track, viewer, rviz, params_file, ...) works here too.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ZED = "/zed/zed_node"


def _truthy(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ("true", "1", "yes")


def _arcus_localization_launch() -> str | None:
    try:
        share = get_package_share_directory("arcus_localization")
    except Exception:
        return None
    path = os.path.join(share, "launch", "localization.launch.py")
    return path if os.path.isfile(path) else None


def _arcus_setup(context, localization_launch: str):
    """Bridge + arcus_localization: the TF owners of the real car."""
    pkg_share = get_package_share_directory("roboracer_bridge")
    use_sim_time = _truthy(context, "use_sim_time")
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "roboracer_sim_bridge.launch.py")
        ),
        launch_arguments={
            "zed": "true",
            "zed_publish_tf": "false",
            "zed_publish_map_tf": "false",  # map -> odom is RTAB-Map's
            "publish_odom_tf": "false",  # odom -> base_link is the EKF's
            "publish_map_tf": "false",  # map -> odom is RTAB-Map's
            "map_frame": "true",
            "publish_clock": "true" if use_sim_time else "false",
            "sensor_noise": LaunchConfiguration("sensor_noise").perform(context),
        }.items(),
    )
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={
            "use_sim_time": "true" if use_sim_time else "false",
            "localization": LaunchConfiguration("localization").perform(context),
            "database_path": LaunchConfiguration("database_path").perform(context),
            "rtabmap_params_file": LaunchConfiguration("rtabmap_params_file").perform(context),
            "rtabmap_viz": LaunchConfiguration("rtabmap_viz").perform(context),
        }.items(),
    )
    return [bridge, localization]


def _launch_setup(context, *_args, **_kwargs):
    localization_launch = _arcus_localization_launch()
    if localization_launch is not None:
        return _arcus_setup(context, localization_launch)
    pkg_share = get_package_share_directory("roboracer_bridge")
    localization = _truthy(context, "localization")
    use_sim_time = _truthy(context, "use_sim_time")
    database = os.path.abspath(
        os.path.expanduser(LaunchConfiguration("database_path").perform(context))
    )

    bridge_args = {
        "zed": "true",
        "zed_publish_tf": "true",  # odom -> zed_camera_link comes from the ZED odometry
        "zed_publish_map_tf": "false",  # map -> odom is RTAB-Map's
        "publish_clock": "true" if use_sim_time else "false",
    }
    # Launch configurations are shared with the included launch: any bridge argument given on
    # the command line (track, viewer, rviz, params_file, ...) reaches it as is. Declaring one
    # here with an empty default would override the bridge launch's own default.
    bridge_args["sensor_noise"] = LaunchConfiguration("sensor_noise").perform(context)

    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "roboracer_sim_bridge.launch.py")
        ),
        launch_arguments=bridge_args.items(),
    )

    params_file = LaunchConfiguration("rtabmap_params_file").perform(context).strip() or os.path.join(
        pkg_share, "config", "rtabmap_sim.yaml"
    )
    params_file = os.path.abspath(os.path.expanduser(params_file))
    # Set here because they follow launch arguments; everything else is in the YAML.
    overrides = {
        "use_sim_time": use_sim_time,
        "database_path": database,
        "Mem/IncrementalMemory": "false" if localization else "true",
        "Mem/InitWMWithAllNodes": "true" if localization else "false",
    }
    parameters = [params_file, overrides]
    remappings = [
        ("rgb/image", f"{ZED}/rgb/color/rect/image"),
        ("rgb/camera_info", f"{ZED}/rgb/color/rect/camera_info"),
        ("depth/image", f"{ZED}/depth/depth_registered"),
        ("odom", f"{ZED}/odom"),
        ("imu", f"{ZED}/imu/data"),
    ]

    rtabmap = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        namespace="rtabmap",
        output="screen",
        parameters=parameters,
        remappings=remappings,
        # A new map every run unless localizing in the saved one.
        arguments=[] if localization else ["-d"],
    )

    actions = [bridge, rtabmap]
    if _truthy(context, "rtabmap_viz"):
        actions.append(
            Node(
                package="rtabmap_viz",
                executable="rtabmap_viz",
                name="rtabmap_viz",
                namespace="rtabmap",
                output="log",
                parameters=parameters,
                remappings=remappings,
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sensor_noise",
                default_value="true",
                description="Drifting ZED odometry and noisy IMU, so loop closure has drift to fix",
            ),
            DeclareLaunchArgument(
                "localization",
                default_value="false",
                description="Localize in the map at database_path instead of building a new one",
            ),
            DeclareLaunchArgument(
                "database_path",
                default_value="~/.ros/rtabmap_sim.db",
                description="RTAB-Map database (overwritten each mapping run)",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Stamp with sim time (/clock); RViz from the bridge launch stays on wall time",
            ),
            DeclareLaunchArgument(
                "rtabmap_params_file",
                default_value="",
                description="RTAB-Map YAML (empty = arcus_localization's config/rtabmap.yaml, "
                "or config/rtabmap_sim.yaml without arcus_localization)",
            ),
            DeclareLaunchArgument("rtabmap_viz", default_value="true", description="Open rtabmap_viz"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
