# roboracer_bridge

Full bidirectional ROS 2 bridge for **RoboRacer Sim** (`roboracer_sim`).

## Build

Inside `/sim_ws`:

```bash
colcon build --packages-select roboracer_bridge --symlink-install
source install/setup.bash
```

## Containers: 2D or 3D stack

`sim_ws/docker-compose.yml` has one container per driving stack, from the same image. Each mounts its stack at `/sim_ws/src/arcus` and keeps its own build (the stacks share package names, so they cannot be built together):

| Stack | Start | Shell |
| --- | --- | --- |
| arcus (2D, lidar) | `docker compose up -d` | `docker exec -it arcus bash` |
| arcus-3D (ZED, shared car model and localization) | `docker compose up -d arcus-3d` | `docker exec -it arcus-3d bash` |

Run one at a time (both use the host network and the sim's ports). `docker compose --profile 3d down` removes both. The build lives in the container, so `colcon build` again after the container is recreated. The JAX cache, maps and uv volumes are shared.

In `arcus-3d`, the bridge finds arcus-3D's `arcus_description` and `arcus_localization` and uses them; in `arcus`, it falls back to the sim's own car model and the ZED-VIO RTAB-Map setup.

## Launch Simulator + Bridge

```bash
ros2 launch roboracer_bridge roboracer_sim_bridge.launch.py track:=bristol_motor_speedway
```

**Startup time.** The sim compiles its physics with JAX. The first launch of a track (or after changing lidar or JAX settings) takes about 60 s; the programs are then saved in `~/.cache/roboracer_sim/jax` (the `roboracer_cache` Docker volume, so it survives rebuilds) and later launches take about 20 s headless, 30 s with the browser viewer. The rest is JAX re-tracing the Python code, which the cache cannot skip. `ROBORACER_SIM_JAX_CACHE=off` disables the cache.

Common launch arguments. `lidar`, `lidar_preset`, `sensor_noise`, `cmd_delay`, `sensor_delay`, `zed` and `zed_publish_tf` override `config/bridge_params.yaml` only when given; leave them out and the YAML value applies.
- `track:=flat_debug` (`bristol_motor_speedway`, `red_bull_ring`, `spa_francorchamps`, `offroad_3d`, etc.)
- `lidar:=true` for the 2-D lidar on `/scan` (`lidar_preset:=f1tenth` or `sick_tim5xx`). Off by default (`enable_lidar: false` in the YAML); changing it recompiles the physics once
- `camera:=true` (`camera_width:=320`, `camera_height:=180`, `camera_fps:=20.0`)
- `drive_topic:=/drive`
- `auto_reset:=false`
- `rate:=1.0`
- `publish_clock:=false`
- `sensor_noise:=true` for drifting `/odom` and noisy `/imu/data` (see below)
- `cmd_delay:=0.03`, `sensor_delay:=0.02`: latency in seconds (`0` is off)
- `rviz:=true`: opens RViz preset for the mode (`rviz/zed.rviz` or `rviz/legacy.rviz`)
- `robot_model:=true`: car URDF in `robot_state_publisher` (`/robot_description`); wheels, steering and suspension move with `/joint_states`. With arcus-3D's `arcus_description` built and sourced, it is that package's model, the one the real car runs (arcus-onboard), so the sim and the car publish the same TF tree (see below). Without it, the URDF is exported from the sim model as before.
- `publish_odom_tf:=true`: the bridge publishes `odom -> base_link` from `/odom` (`false` when an EKF owns it)
- `publish_map_tf:=`: the bridge publishes a fixed `map -> odom`, so `/odom` drift shows in `map -> base_link` (empty = on with arcus-3D's `arcus_description` while the bridge owns `odom -> base_link`; `false` when a localization node owns it)
- `zed:=true`: publish the ZED X topics of `zed-ros2-wrapper` instead of `/camera/*` (see below)

## ZED X emulation (`zed:=true`)

```bash
ros2 launch roboracer_bridge roboracer_sim_bridge.launch.py track:=bristol_motor_speedway zed:=true
```

The sim renders the ZED X stereo pair (12 cm baseline, the model's `zed` camera moved +-6 cm) and the left depth. The bridge publishes them the way [`zed-ros2-wrapper`](https://github.com/stereolabs/zed-ros2-wrapper) does (`camera_model:=zedx`, default parameters), so the same nodes run on the sim and on the car.

| Topic under `/zed/zed_node/` | Type | Format / frame |
|---|---|---|
| `rgb/color/rect/image`, `left/color/rect/image`, `right/color/rect/image` | `Image` | `bgra8` (rectified), `zed_left/right_camera_frame_optical` |
| `.../camera_info` and `.../image/camera_info` | `CameraInfo` | `plumb_bob`, zero distortion, right `P[3] = -fx * 0.12` |
| `depth/depth_registered` (+ `depth/camera_info`) | `Image` | `32FC1` metres; `+inf` too far (sky), `-inf` too close |
| `point_cloud/cloud_registered` | `PointCloud2` | 448x256 organized, `x y z rgb` float32 (`rgb` = B,G,R,A bytes), NaN invalid, `zed_left_camera_frame` |
| `imu/data` | `Imu` | `zed_imu_link`, 50 Hz |
| `odom` | `Odometry` | `odom -> zed_camera_link` (VIO) |
| `pose`, `pose_with_covariance` | `PoseStamped`, `PoseWithCovarianceStamped` | `map` |
| `path_map`, `path_odom` | `Path` | 2 Hz |
| `pose/status`, `odom/status` | `zed_msgs/PosTrackStatus` | needs `ros-jazzy-zed-msgs` |

TF, as the wrapper publishes it: `map -> odom -> zed_camera_link -> zed_camera_center -> zed_left/right_camera_frame(_optical)`, plus `zed_left_camera_frame -> zed_imu_link`. The robot hangs below the camera (`zed_camera_link -> base_link`), and the bridge stops publishing its own `odom -> base_link`. The camera frames come from the `zed_description` URDF in `/zed/zed_state_publisher`, as `zed_camera.launch.py` does; without that package the bridge publishes them itself.

- **Map frame.** As with the real ZED, `map` starts at the camera's first pose, gravity aligned. `/ground_truth/odom` moves to frame `world`, and `world -> map` is published on the first frame.
- **Pose vs odom.** `~/pose` is exact, standing in for area memory and loop closure. `~/odom` is exact too, unless `sensor_noise:=true`. Then it drifts like VIO (`zed_vio_*` in `config/bridge_params.yaml`) and `map -> odom` carries the correction.
- **Car robot model (`arcus_description`).** With arcus-3D's `arcus_description` installed, `robot_state_publisher` publishes `base_link -> imu_link`, the ZED mount and the ZED frames, exactly as on the car. The bridge then leaves those to it. The camera hangs below `base_link`, so the camera-rooted tree described above is off: `zed_publish_tf` and `zed_publish_map_tf` are forced to `false`, `odom -> base_link` comes from the bridge (or an EKF). Without a localization stack, the bridge also publishes a fixed `map -> odom` (`publish_map_tf`, on by default while it owns `odom -> base_link`; `rtabmap_sim.launch.py` turns it off), so `world -> map -> odom -> base_link` is complete and RViz opens with fixed frame `map`. Nothing corrects the odometry: with `sensor_noise:=true`, `map -> base_link` drifts like `/odom`. The ZED's `~/odom` and `path_odom` are then given in that same `odom` frame (the sim world), so they line up with `path_map` and the car; they drift apart only by the ZED's own VIO drift (`zed_vio_*`). robot_state_publisher runs with `ignore_timestamp: true`, so the wheel TFs follow every `/joint_states` instead of 20 Hz (at 20 Hz the wheels trailed the car in RViz). `zed_left_camera_frame -> zed_imu_link` stays with the bridge, as with the real wrapper. Run the `arcus-3d` container, where arcus-3D is mounted at `/sim_ws/src/arcus` (see below).
- **RTAB-Map.** `ros2 launch roboracer_bridge rtabmap_sim.launch.py` runs arcus-3D's `arcus_localization`, the car's localization: an EKF (wheel `/odom`, `/imu/data`, ZED orientation) owns `odom -> base_link` and RTAB-Map on the RGB-D stream owns `map -> odom`. Without `arcus_localization`, the older setup runs: RTAB-Map on the ZED odometry, with `zed_publish_map_tf:=false` so RTAB-Map owns `map -> odom`. Sensor noise is on by default so the odometry drifts; `localization:=true` reuses the saved map. Its parameters are in `config/rtabmap_sim.yaml` (or `rtabmap_params_file:=`). Needs `ros-jazzy-rtabmap-ros`.
- **EKF setups.** `zed_publish_tf:=false` leaves `odom -> base_link` to the bridge (or to your EKF). The camera is then a child of `base_link`.
- **Launch arguments.** `zed_width:=960 zed_height:=600` (HD1200 / 2), `zed_fps:=15.0`, `zed_fovy:=0` (vertical FOV; `0` keeps the model's 70 deg, a ZED X is about 80), `zed_publish_tf:=true`, `zed_urdf:=true`. Depth range, cloud rate and resolution, and path settings are the `zed_*` parameters in `config/bridge_params.yaml`, named after the wrapper's.
- **Turning streams off.** `zed_publish_left`, `zed_publish_right`, `zed_publish_depth` and `zed_publish_point_cloud` in `config/bridge_params.yaml` (all `true` by default). A stream that is off has no topic, and the sim skips its render pass (each of left, right and depth is one pass, about a third of the camera cost). The point cloud needs depth and the left image, so those are still rendered while it is on. With all four off, pose, odom, paths, TF and IMU still publish at `zed_fps`.
  - Visual SLAM (RTAB-Map RGB-D): left + depth.
  - Stereo matching of your own: left + right.
  - Geometric obstacle detection: point cloud only (left and depth are rendered but not published). Set `zed_fps` to `zed_point_cloud_freq` so no frame is rendered for nothing.
  - Vision-only centreline following: left only.
- **Cost.** Rendering two colour views and one depth view at 960x600 takes about 25 ms per frame. Headless, the sim keeps real time at 15 Hz; with the browser viewer it can fall behind. Lower `zed_fps` or the resolution if so.
- **RViz.** The launch opens RViz with `rviz/zed.rviz` (fixed frame `map`, camera follows the car). Turn it off with `rviz:=false`, or use your own file with `rviz_config:=/path/to/file.rviz`. Things to check while driving:
  - The coloured **point cloud** sits on the track and kerbs seen in the **Left** image. If it floats or tilts, the camera frames are wrong.
  - With `lidar:=true`, the **/scan** points line up with the walls in the cloud (lidar and camera agree through TF).
  - The green **ground truth** arrow sits on the ZED **pose** axes and on the green **path_map** line.
  - With `sensor_noise:=true`, the orange **path_odom** (VIO) slowly peels away from the green **path_map**, and `map -> odom` in the TF display moves.
  - **Depth** is dark near and bright far (0-8 m). The sky shows as the far colour, since it is `+inf`.
  - The **Right** image (off by default) is shifted relative to **Left**: near objects move more.
- **Props.** Objects placed with the viewer's map editor (cones, trees, barriers) exist in the physics only as their collision boxes, so the cameras, depth and point cloud show them as grey boxes of the same size, like the sim's own depth camera; the meshes are drawn only in the browser viewer. Placing props while the sim runs rebuilds the physics; the bridge follows it and reopens the cameras.
- **Not emulated.** No spatial mapping (`~/mapping/fused_cloud`): build maps with a SLAM node on the published topics. No compressed `image_transport` topics, raw or gray images, disparity, confidence, object detection or services. No stereo matching noise: depth is exact geometry.

## Realism: noise and latency

The simulator's state is exact, and by default the bridge publishes it as is. Turn these on to degrade it like the real car's sensors:

- With `sensor_noise:=true`, `/odom` (and the `odom -> base_link` TF) is dead-reckoned from noisy, 3 %-mis-scaled wheel speed and a biased yaw rate, so it **drifts** like VESC odometry. It re-syncs to the true pose after a reset or placement.
- With `sensor_noise:=true`, `/imu/data` gets white noise plus a constant per-run bias on the gyro and accelerometer, and its heading drifts with the gyro bias. Covariances are filled in.
- `/ground_truth/odom` always carries the exact pose (frame `map`, or `world` with `zed:=true`), for measuring localization error.
- With `cmd_delay`/`sensor_delay` above 0, `/drive` commands reach the sim `cmd_delay` seconds late; sensor messages are published `sensor_delay` seconds late but stamped when captured.

Noise levels are in `config/bridge_params.yaml` (`odom_*`, `imu_*`, `noise_seed`). To test against realistic sensors, for example: `sensor_noise:=true cmd_delay:=0.03 sensor_delay:=0.02`.

## Topics & Services

### Subscribed
- `/drive` (`ackermann_msgs/msg/AckermannDriveStamped`): steering angle (rad) and target speed (m/s)
- `/cmd_vel` (`geometry_msgs/msg/Twist`): optional Twist fallback converted via bicycle model
- `/initialpose` (`geometry_msgs/msg/PoseWithCovarianceStamped`): place the car at `(x, y, yaw)`
- `/roboracer/reset` (`std_msgs/msg/Empty`): reset car to start line

### Services
- `/roboracer/reset` (`std_srvs/srv/Trigger`): reset car to start line

### Published
- `/odom` (`nav_msgs/msg/Odometry`): pose (`odom`) and body-frame twist (`base_link`); drifts when `sensor_noise:=true`
- `/ground_truth/odom` (`nav_msgs/msg/Odometry`): exact pose (`map`; `world` with `zed:=true`) and twist
- `/imu/data` (`sensor_msgs/msg/Imu`): orientation, body angular velocity, specific force acceleration
- `/scan` (`sensor_msgs/msg/LaserScan`): 2-D LiDAR scan (`laser`), only with `enable_lidar: true` / `lidar:=true`
- `/zed/zed_node/*` with `zed:=true`: see the ZED X section; replaces the two `/camera/*` entries below
- `/camera/rgb/image_raw` (`sensor_msgs/msg/Image`, `rgb8`) + `/camera/rgb/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/camera/depth/image_rect_raw` (`sensor_msgs/msg/Image`, `32FC1` metres) + `/camera/depth/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/joint_states` (`sensor_msgs/msg/JointState`): steering, suspension, and wheel joints
- `/roboracer/telemetry` (`std_msgs/msg/String`): JSON telemetry (lap count/times, progress, lateral/heading error, slip, collision/rollover/offroad, surface traction, reward)
- `/roboracer/speed` (`std_msgs/msg/Float32`): current forward speed (m/s)
- `/robot_description` (`std_msgs/msg/String`, from `robot_state_publisher`): car URDF; its TF covers wheels, steering and suspension
- `/tf` & `/tf_static`: `odom -> base_link` and sensor frames (`imu_link`, `laser`, `zed_camera_link`, `zed_camera_optical_frame`); ZED frames with `zed:=true`

## Sensor mounts

Sensor positions come from the sim's car model, `roboracer_sim/models/vehicle.xml`. There are no offsets in the YAML. To move a sensor, edit the XML. Rendering, the scan and the published TFs all follow it.

`base_link` is the XML's `<site name="base_link">`, on the rear axle (16 cm behind the chassis body origin). `/odom`, `/ground_truth/odom`, the ZED pose, every sensor TF and the URDF root all use it, and `/initialpose` places it. Velocities are those of the rear-axle point, so the lateral speed stays near zero in a turn (the usual Ackermann reference for pure pursuit).

| Sensor | In `vehicle.xml` (inside body `chassis`; TFs are relative to the `base_link` site) | Used for |
|---|---|---|
| ZED X | `<camera name="zed" pos=... xyaxes=...>`, the point midway between the lenses | Rendering the stereo pair and depth; TF `base_link -> zed_camera_link` (or `camera_link`), including tilt |
| IMU | `<site name="imu">` | TF `base_link -> imu_link` |
| 2-D lidar | `<site name="lidar">` | Where the sim casts the scan from (forward and up only: its 2-D model ignores a sideways offset or tilt); TF `base_link -> laser` |

The worker reads them from the compiled model and sends them with every frame. The bridge publishes the static TFs when the first frame arrives and logs the values. Two limitations:
- The IMU readings are the chassis origin's motion (rotated into `imu_link` axes), without the lever arm to the `imu` site.
- Changing `vehicle.xml` recompiles the physics on the next launch (about 60 s).

## Car model (URDF)

There is no hand-written URDF. At launch, `roboracer_bridge/urdf_export.py` exports one from the sim's own MuJoCo car (`vehicle.xml`) into `~/.cache/roboracer_sim/car_urdf/`. It re-exports only when `vehicle.xml` or the exporter changes.

- **Links** are the MuJoCo bodies under `chassis`. The root `base_link` is the XML's `base_link` site (rear axle, the frame the bridge's odometry tracks); link `chassis` hangs off it through a fixed joint.
- **Joints** keep MuJoCo's names (`wheel_fl_steering`, `wheel_fl_suspension`, `wheel_fl_throttle`, ...). These are the names on `/joint_states`, so RViz shows the real steering angle, suspension travel and wheel spin.
- **Meshes** are written from the compiled model. MuJoCo re-centres meshes at compile time, so the original STL files would be misplaced.
- **Checked:** every visual matches MuJoCo's geom pose with all joints at rest.

In RViz this is the **Car** display, on in both presets. The car meshes include the ZED X, so the separate **ZED X model** display is off by default in `zed.rviz`.

