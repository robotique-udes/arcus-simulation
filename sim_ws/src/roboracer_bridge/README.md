# roboracer_bridge

Full bidirectional ROS 2 bridge for **RoboRacer Sim** (`roboracer_sim`).

## Build

Inside `/sim_ws`:

```bash
colcon build --packages-select roboracer_bridge --symlink-install
source install/setup.bash
```

## Launch Simulator + Bridge

```bash
ros2 launch roboracer_bridge roboracer_sim_bridge.launch.py track:=bristol_motor_speedway
```

Common launch arguments:
- `track:=flat_debug` (`bristol_motor_speedway`, `red_bull_ring`, `spa_francorchamps`, `offroad_3d`, etc.)
- `lidar:=true` (`lidar_preset:=f1tenth` or `sick_tim5xx`)
- `camera:=true` (`camera_width:=320`, `camera_height:=180`, `camera_fps:=20.0`)
- `drive_topic:=/drive`
- `auto_reset:=false`
- `rate:=1.0`
- `publish_clock:=false`
- `sensor_noise:=false`: set `true` for drifting `/odom` and noisy `/imu/data` (see below)
- `cmd_delay:=0.0`, `sensor_delay:=0.0`: latency in seconds (`0` is off)

## Realism: noise and latency

The simulator's state is exact, and by default the bridge publishes it as is. Turn these on to degrade it like the real car's sensors:

- With `sensor_noise:=true`, `/odom` (and the `odom -> base_link` TF) is dead-reckoned from noisy, 3 %-mis-scaled wheel speed and a biased yaw rate, so it **drifts** like VESC odometry. It re-syncs to the true pose after a reset or placement.
- With `sensor_noise:=true`, `/imu/data` gets white noise plus a constant per-run bias on the gyro and accelerometer, and its heading drifts with the gyro bias. Covariances are filled in.
- `/ground_truth/odom` always carries the exact pose (frame `map`), for measuring localization error.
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
- `/ground_truth/odom` (`nav_msgs/msg/Odometry`): exact pose (`map`) and twist
- `/imu/data` (`sensor_msgs/msg/Imu`): orientation, body angular velocity, specific force acceleration
- `/scan` (`sensor_msgs/msg/LaserScan`): 2-D LiDAR scan (`laser`)
- `/camera/rgb/image_raw` (`sensor_msgs/msg/Image`, `rgb8`) + `/camera/rgb/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/camera/depth/image_rect_raw` (`sensor_msgs/msg/Image`, `32FC1` metres) + `/camera/depth/camera_info` (`sensor_msgs/msg/CameraInfo`)
- `/joint_states` (`sensor_msgs/msg/JointState`): steering, suspension, and wheel joints
- `/roboracer/telemetry` (`std_msgs/msg/String`): JSON telemetry (lap count/times, progress, lateral/heading error, slip, collision/rollover/offroad, surface traction, reward)
- `/roboracer/speed` (`std_msgs/msg/Float32`): current forward speed (m/s)
- `/tf` & `/tf_static`: `odom -> base_link` and sensor frames (`imu_link`, `laser`, `zed_camera_link`, `zed_camera_optical_frame`)
