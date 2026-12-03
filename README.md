# Under Pressure AUV Team: Software Assignments

Weekly software assignments (ROS 2 Humble, Gazebo Fortress, C++17).

## Contents
- [Week 1: Heartbeat and camera bridge](#week-1)
- [Week 2: Red target detection and tracking](#week-2)
  - [Environment and dependencies](#environment-and-dependencies-1)
  - [Build and run](#build-and-run-1)
  - [Nodes, topics and QoS](#nodes-topics-and-qos)
  - [Parameters](#parameters)
  - [Detection algorithm](#detection-algorithm)
  - [Target path](#target-path)
  - [Evaluation](#evaluation)
  - [Demo commands](#demo-commands)
  - [Sources and AI assistance](#sources-and-ai-assistance)
- [Week 3](#week-3)

---

## Week 1

<details>
<summary><b>Week 1 details</b> (click to expand)</summary>

Under Pressure AUV Team, Week 1 Software Assignment.

### Environment & Dependencies
* **OS:** Ubuntu 22.04 LTS
* **ROS:** ROS 2 Humble
* **Simulator:** Gazebo Fortress
* **Dependencies:** `rclcpp`, `std_msgs`, `sensor_msgs`, `ros_gz_sim`, `ros_gz_bridge`, `rqt_image_view`

### Build & Run
```bash
git clone git@github.com:eauzun/upauv_assignment.git
cd upauv_assignment
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Launch simulation, bridge, and all nodes
ros2 launch up_week1 week1.launch.py
```

*(If using Docker, allow GUI access on host first: `xhost +local:docker`)*

View camera stream in a separate terminal:
```bash
ros2 run rqt_image_view rqt_image_view
```

The launch file takes an optional `world:=<path.sdf>` argument (default: `up_week1/worlds/test_world.sdf`). Week 2 uses it to load its own world.

### Nodes & Topics

| Node | Role | Topic | Message Type |
| :--- | :--- | :--- | :--- |
| `heartbeat_publisher` | Publishes candidate name & sequence number (1 Hz) | `/up/heartbeat` | `std_msgs/msg/String` |
| `heartbeat_subscriber` | Subscribes to `/up/heartbeat` and logs messages | `/up/heartbeat` | `std_msgs/msg/String` |
| `camera_monitor` | Reports width, height, encoding & frame count (1 Hz) | `/camera/image_raw` | `sensor_msgs/msg/Image` |
| `parameter_bridge` | Bridges Gazebo camera feed to ROS 2 | `/camera/image_raw` | `sensor_msgs/msg/Image` |

### World Objects (`worlds/test_world.sdf`, `up_test_world`)

| Object | Geometry | Position (`x, y, z` m) | Orientation (`r, p, y` rad) |
| :--- | :--- | :--- | :--- |
| `pool` (floor + walls) | Static `box` (`8.4 × 8.4 m`) | `0, 0, -2.1` (floor) | `0, 0, 0` |
| `red_target` | Red `box` (`3.0 × 0.15 × 0.02 m`) | `0, -1.5, -1.99` | `0, 0, 0` |
| `fish_1` | `capsule` + `box` | `-1.5, 1.5, -1.0` | `0, 0, 0.5` |
| `fish_2` | `capsule` + `box` | `1.5, -0.5, -1.5` | `0, 0, -0.8` |
| `block_1` | `cylinder` (`r=0.3, l=0.6`) | `0, 2.0, -1.7` | `0, 0, 0` |
| `fixed_camera` | RGB camera (`640×480`, `10 Hz`) | `0, -3.8, -1.0` | `0, 0.25, 1.5` |

</details>

---

## Week 2

<details open>
<summary><b>Week 2 details</b> (click to collapse)</summary>

Classical (non-deep-learning) red target detection in the Gazebo camera stream, published through ROS 2 interfaces, with a moving target, distractors, an occluding pillar, two lighting setups and a measurement tool.

### Environment and dependencies

* Ubuntu 22.04 LTS, ROS 2 Humble, Gazebo Fortress (`ign gazebo`), C++17, Python 3
* ROS packages: `rclcpp`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `vision_msgs`, `cv_bridge`, `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_interfaces`, `rqt_image_view` (viewer), `up_week1`
* Libraries: OpenCV (via `cv_bridge`), `ignition-transport11`, `ignition-msgs8`

```bash
sudo apt install ros-humble-vision-msgs ros-humble-cv-bridge ros-humble-rqt-image-view \
  ros-humble-ros-gz libignition-transport11-dev libignition-msgs8-dev
```

### Build and run

`up_week1` and `up_week2` live in the same repository. Always build from the workspace root.

```bash
git clone git@github.com:eauzun/upauv_assignment.git
cd upauv_assignment
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch up_week2 week2.launch.py
```

Launch arguments:

| Argument | Values | Default | Effect |
| :--- | :--- | :--- | :--- |
| `lighting` | `normal`, `dim` | `normal` | Selects `worlds/test_world_w2.sdf` or `test_world_w2_dim.sdf` and the matching detector yaml |
| `use_mover` | `true`, `false` | `true` | `false` keeps the target at its fixed position (0, 0, -1.3) |
| `params_file` | path | per lighting | Detector parameter file (`config/detector.yaml` or `config/detector_dim.yaml`) |

The launch file includes the Week 1 launch (Gazebo, camera bridge, heartbeat nodes, camera monitor) with `world:=<week2 world>`, then starts a `/clock` bridge, `red_target_detector` and `target_mover`. Viewers are started separately:

```bash
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

The dim world differs from the normal world only in the sun light (diffuse 0.6 → 0.3, specular 0.1 → 0.05). The detector code is identical; only the parameter file differs.

### Nodes, topics and QoS

| Node | Role |
| :--- | :--- |
| `target_mover` | Moves `red_target` along the path in `config/target_path.yaml` by calling the Gazebo `/world/up_test_world/set_pose` service; publishes ground truth |
| `red_target_detector` | HSV-based red target detection, publishes detections, flag, offset and debug image |
| `evaluate.py` | Measures detection rate, false detection rate and center error against ground truth |
| Week 1 nodes | `heartbeat_publisher`, `heartbeat_subscriber`, `camera_monitor` (unchanged) |

| Topic | Type | Publisher | Notes |
| :--- | :--- | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | bridge | Input (`rgb8` or `bgr8`), 10 Hz |
| `/vision/detections` | `vision_msgs/msg/Detection2DArray` | detector | Pixel center and size, sorted by area (descending); empty array when nothing is found |
| `/vision/target_detected` | `std_msgs/msg/Bool` | detector | Debounced presence of the largest valid candidate |
| `/vision/target_offset` | `geometry_msgs/msg/PointStamped` | detector | x, y: normalized offset from image center in [-1, 1] (right/down positive); z: target area / image area. Not published when there is no detection |
| `/vision/debug_image` | `sensor_msgs/msg/Image` | detector | `bgr8`, bounding box and center marker |
| `/target_mover/ground_truth` | `geometry_msgs/msg/PointStamped` | mover | World position of the target, 20 Hz, used by the evaluator |
| `/clock` | `rosgraph_msgs/msg/Clock` | bridge | Sim time for the mover |

All outputs copy `header.stamp` and `frame_id` from the processed input image.

**QoS (current shared detector):** input subscription reliable, keep last 5; `/vision/detections`, `/vision/target_detected`, `/vision/target_offset` reliable, keep last 10; `/vision/debug_image` best effort, keep last 1.

### Parameters

Loaded from `config/detector.yaml` (or `detector_dim.yaml`) and changeable at runtime with `ros2 param set /red_target_detector <name> <value>`. Invalid values are rejected. Use matching types (`s_min 200` for ints, `min_area 50.0` for doubles).

| Parameter | Type | Default | Meaning |
| :--- | :--- | :--- | :--- |
| `h1_low`, `h1_high` | int | 0, 6 | Lower red hue range (OpenCV H, 0-180) |
| `h2_low`, `h2_high` | int | 174, 180 | Upper red hue range (red wraps around 180) |
| `s_min` | int | 120 (dim: 110) | Minimum saturation (0-255) |
| `v_min` | int | 70 (dim: 30) | Minimum value/brightness (0-255) |
| `min_area` | double | 80.0 (dim: 60.0) | Smallest accepted contour area in px², must be ≥ 0 |
| `max_area_ratio` | double | 0.5 | Largest accepted area as a fraction of the image, in (0, 1] |
| `morph_kernel` | int | 3 | Odd kernel size (1-31) for opening/closing |
| `confirm_frames` | int | 3 | Consecutive frames with a candidate needed to set `target_detected` true |
| `lost_frames` | int | 3 | Consecutive frames without a candidate needed to set it false |
| `stream_timeout` | double | 1.0 | Seconds without images before the node reports "no target" |
| `publish_debug` | bool | true | Enables `/vision/debug_image` |

### Detection algorithm

1. Convert the image to `bgr8` (handles `rgb8` and `bgr8` input), then to HSV.
2. Threshold two hue ranges (red wraps around hue 0/180) with the saturation and value minimums, and OR the masks.
3. Morphological opening (removes speckle) and closing (fills gaps) with an elliptical kernel.
4. Find external contours; keep those with `min_area ≤ area ≤ max_area_ratio × image area`.
5. Sort candidates by area (descending); the largest is the target.
6. Debounce: `confirm_frames` consecutive hits set `target_detected` true, `lost_frames` consecutive misses set it false, so a single noisy frame does not change the state.
7. Publish detections, flag, offset (only when a candidate exists) and debug image.
8. A watchdog sets `target_detected` false if no image arrives for `stream_timeout` seconds; processing resumes by itself when the stream returns. Empty or corrupt images are ignored.

The node logs once per second: processed frames, detection state, center (px), area and average processing time (ms).

### Target path

Defined in `config/target_path.yaml` (waypoints with `move_time` and `hold_time`), repeated identically every run. Positions are in world coordinates.

TODO: paste the table from `target_path.yaml` (label, x, y, z, move_time, hold_time) and the total cycle time. The path must contain: hold in view (≥ 5 s), displacement ≥ 1 m in view, occlusion behind the pillar, out of view (≥ 3 s), re-entry.

Scene objects: red target (`red_target`), blue sphere `object_blue` (clearly different colour distractor), orange cube `object_orange` (near-red distractor), `occlusion_pillar` (cylinder r=0.24, at (-0.65, -1.2)), plus fish and block from Week 1.

### Evaluation

Ground truth is the target's world position published by the mover, projected into the image with the camera geometry from the SDF. A frame counts as *visible* when the target is fully inside the image and not behind the pillar, and as *invisible* when it is outside the image or centred behind the pillar. Partially occluded frames and the first `settle_frames` (default 4) frames after each visible/invisible change are skipped, because ground truth is asynchronous and the detector is intentionally debounced.

```bash
ros2 run up_week2 evaluate.py --ros-args -p lighting:=normal -p frames:=600 -p out_dir:=docs
```

| Lighting | Frames | Detection rate (≥ 90 %) | False detection (≤ 5 %) | Mean center error (≤ 10 px) |
| :--- | :--- | :--- | :--- | :--- |
| normal | TODO | TODO | TODO | TODO |
| dim | TODO | TODO | TODO | TODO |

Distractor check with default parameters: the orange cube is not detected. Raising `h1_high` to 25 makes it a false detection (screenshot in `docs/screenshots/`).

### Demo commands

```bash
ros2 launch up_week2 week2.launch.py                      # everything
ros2 launch up_week2 week2.launch.py lighting:=dim        # dim lighting
ros2 launch up_week2 week2.launch.py use_mover:=false     # static target
ros2 topic echo /vision/target_detected
ros2 topic echo /vision/target_offset
ros2 param set /red_target_detector s_min 200
ros2 param set /red_target_detector min_area -5.0         # rejected
```

### Sources and AI assistance

- OpenCV HSV thresholding and contour documentation, ROS 2 Humble and Gazebo Fortress documentation.
- AI assistance (Claude, Anthropic) was used for code drafts, debugging and the evaluation tool. TODO: list which parts, and confirm you can explain all of them.

</details>

---

## Week 3

<details open>
<summary><b>Week 3 details</b> (click to collapse)</summary>

Autonomous exploration of an unknown maze, custom EKF sensor fusion and visual approach to a red target. The work extends Week 1 and Week 2 on Ubuntu 22.04, ROS 2 Humble and Gazebo Fortress. Estimation, mapping, planning and control are implemented in the project; no Nav2, slam_toolbox, Cartographer or robot_localization is used.

### Environment and dependencies

* Ubuntu 22.04 LTS, ROS 2 Humble, Gazebo Fortress (`ign gazebo`), C++17 and Python 3.
* ROS packages: `rclcpp`, `rclpy`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `vision_msgs`, `rcl_interfaces`, `rosgraph_msgs`, `tf2_ros`, `cv_bridge`, `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_interfaces`, `launch`, `launch_ros`, `ament_index_python` and `rviz2`.
* Libraries: Eigen, OpenCV, matplotlib; the Week 2 package also uses `ignition-transport11` and `ignition-msgs8`.
* `up_week1` and `up_week2` must be present in the same workspace. Their executables are reused from the original packages.

```bash
sudo apt install ros-humble-vision-msgs ros-humble-cv-bridge ros-humble-nav-msgs \
  ros-humble-tf2-ros ros-humble-ros-gz ros-humble-rviz2 \
  libeigen3-dev libopencv-dev libignition-transport11-dev libignition-msgs8-dev \
  python3-matplotlib
```

### Build and run

Run from the workspace root:

```bash
git clone git@github.com:eauzun/upauv_assignment.git
cd upauv_assignment
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

# Use the same values in all terminals belonging to this session.
export ROS_DOMAIN_ID=73
export IGN_PARTITION=up_week3_session
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal evaluate:=true rviz:=true
```

The launch starts Gazebo, the vehicle, sensor bridges, previous-week nodes, the estimator and explorer. Exploration begins automatically after stationary calibration. `evaluate:=true` adds the independent evaluator; `rviz:=true` opens the supplied map/path/camera configuration. Both are optional.

Close the previous launch before starting another session. Each of `/cmd_vel`, `/odometry/raw` and `/odometry/filtered` should have one publisher. Use a new `run_id` when collecting a new evaluation. In Docker, run GUI commands from an authorized host display; the optional host helper handles display access for container root.

Launch arguments:

| Argument | Values / type | Default | Effect |
| :--- | :--- | :--- | :--- |
| `maze` | `a`, `b` | `a` | Selects `worlds/maze_a.sdf` or `maze_b.sdf` |
| `lighting` | `normal`, `dim` | `normal` | Selects sun lighting and the matching Week 2 detector configuration |
| `x`, `y`, `yaw` | metres, metres, radians | `-5.0`, `-5.0`, `0.0` | Vehicle start pose |
| `z` | metres | `-1.0` | Fixed operating depth |
| `spawn_delay` | wall seconds | `6.0` | Wait before spawning the vehicle |
| `params_file` | YAML path | per lighting | Overrides the detector configuration |
| `evaluate` | bool | `false` | Records independent task and odometry metrics |
| `evaluation_dir` | directory | `/tmp/week3_results` | Evaluation output directory |
| `run_id` | string | `manual` | Name of the evaluation run |
| `rviz` | bool | `false` | Opens `config/week3.rviz` |
| `dropout` | bool | `false` | Adds the separate 60–65 simulation-second DVL interruption |

Normal and dim use the same binaries. Dim lighting reduces sun diffuse intensity from 0.6 to 0.3. Detector thresholds change through YAML: normal `s_min=120`, `v_min=70`, `min_area=80`; dim `s_min=110`, `v_min=30`, `min_area=60`.

### Vehicle and sensor model

The `auv_hex` model has a 0.54 × 0.47 × 0.25 m collision box, mass 12.5 kg and principal inertia values 0.19 / 0.36 / 0.44 kg·m². Gazebo VelocityControl applies body velocity directly. Gravity is disabled and motion is planar at fixed depth. Thruster visuals do not represent a simulated thrust/drag model. Direct velocity control keeps the task focused on perception, estimation and unknown-maze navigation; buoyancy, added mass, hydrodynamics and current are outside this model.

Movement interface: `/cmd_vel`, `geometry_msgs/msg/Twist`. `linear.x` is forward and `linear.y` is left, in m/s; `angular.z` is yaw rate, in rad/s. Other components are zero.

| Sensor / source | Rate | Noise and bias | Consumer and purpose |
| :--- | :--- | :--- | :--- |
| Forward camera | 10 Hz nominal | 640×480 RGB, FOV 1.22 rad, Gaussian intensity σ=0.015 | `red_target_detector` finds the target; `maze_explorer` uses bbox/offset for visual tracking |
| IMU gyro z | 50 Hz | σ=0.005 rad/s, bias mean 0.002 rad/s, bias σ=0.0005 rad/s | EKF yaw prediction and raw yaw integration |
| IMU acceleration x/y | 50 Hz | σ=0.05 m/s² | EKF body-velocity prediction |
| Command-derived DVL-like velocity | 10 Hz | σ=0.01 m/s; x/y bias +0.005 / -0.003 m/s | EKF velocity correction and raw odometry integration |
| Magnetometer | 50 Hz | σ=5e-7 T per axis | EKF relative yaw correction against the startup reference |
| Horizontal range ring | 10 Hz | 360 beams, 0.05–8 m, σ=0.01 m | Online occupancy grid, lateral centering, planning and surrounding footprint safety |
| Front proximity | 15 Hz | Five rays, 25° cone, 0.02–8 m, σ=0.01 m | Checks target distance against image-height range |
| Left/right proximity | 15 Hz | Five rays, 25° cone, 0.02–8 m, σ=0.01 m | Separate Range outputs are retained; the active controller uses ring beams for lateral safety |
| Bottom proximity | 15 Hz | Five rays, 25° cone, 0.02–8 m, σ=0.01 m | Prevents movement without sufficient floor clearance |
| Contact sensor | 20 Hz | Discrete Gazebo contact events | Collision measurement in evaluation only |

Noise values are synthetic simulation choices. Velocity noise and bias produce measurable drift, while range noise is smaller than the 0.10 m safety clearance. The DVL-like source derives velocity from held commands, not ground truth; it cannot observe slip or collision-induced velocity changes. Magnetometer feedback reduces gyro drift without reading truth orientation. IMU orientation fields are ignored. The range ring adds rear coverage for backward/lateral recovery. A full 3D scan was omitted because motion is planar and walls cover the sensing height. Bottom range is a clearance guard, not a depth estimator.

### Nodes, topics and QoS

| Node | Role |
| :--- | :--- |
| `heartbeat_publisher` | Publishes name and sequence number from Week 1 |
| `heartbeat_subscriber` | Receives and logs the heartbeat from Week 1 |
| `camera_monitor` | Logs image size, encoding and frame count from Week 1 |
| `red_target_detector` | Runs the Week 2 HSV/contour/debounce detector |
| `clock_bridge`, camera/vehicle bridges | Transfer simulation time, images, sensor data and commands |
| `dvl_sim` | Publishes noisy, biased command-derived body velocity |
| `range_sim` | Converts directional acoustic LaserScan messages into Range messages |
| `raw_odometry` | Integrates gyro and DVL-like velocity for comparison |
| `state_estimator` | Own EKF with calibration, covariance and TF |
| `maze_explorer` | Own mapping, frontier selection, planning, control and target tracking |
| `week3_evaluator` | Optional ground-truth comparison, collision and completion verification |
| `dvl_dropout_test` | Optional timed DVL publishing interruption |

| Topic | Message type | Publisher / use |
| :--- | :--- | :--- |
| `/up/heartbeat` | `std_msgs/msg/String` | Week 1 publisher/subscriber, 1 Hz |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Camera bridge; Week 1 monitor and Week 2 detector remain active |
| `/vision/detections` | `vision_msgs/msg/Detection2DArray` | Detector bbox data; empty array when no valid candidate exists |
| `/vision/target_detected` | `std_msgs/msg/Bool` | Debounced detector presence flag |
| `/vision/target_offset` | `geometry_msgs/msg/PointStamped` | Normalized x/y offset and area fraction; only published when detected |
| `/vision/debug_image` | `sensor_msgs/msg/Image` | Detector annotated `bgr8` image |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | EKF prediction and raw odometry |
| `/imu/mag` | `sensor_msgs/msg/MagneticField` | EKF heading correction |
| `/dvl/velocity` | `geometry_msgs/msg/TwistWithCovarianceStamped` | Body velocity measurement |
| `/navigation/scan` | `sensor_msgs/msg/LaserScan` | Horizontal range ring |
| `/acoustic/{front,left,right,bottom}_range` | `sensor_msgs/msg/Range` | Converted directional measurements |
| `/odometry/raw` | `nav_msgs/msg/Odometry` | Raw integrated estimate |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF estimate, nominal 50 Hz, including covariance |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom -> base_link` from the estimator |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Explorer command |
| `/explorer/path` | `nav_msgs/msg/Path` | Estimated traveled path |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Online map in `odom` |
| `/explorer/status` | `std_msgs/msg/String` | State and freshness diagnostics |
| `/mission/complete` | `std_msgs/msg/Bool` | Latched task result, initialized false |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | Evaluation/visualization only |
| `/auv/contact` | `ros_gz_interfaces/msg/Contacts` | Evaluation only |
| `/evaluation/ground_truth_path` | `nav_msgs/msg/Path` | Truth path transformed into launch-local `odom` for RViz |
| `/evaluation/raw_path` | `nav_msgs/msg/Path` | Raw comparison path for RViz |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation time |

**QoS:** camera input to the shared detector is reliable, keep last 5. Detector detections/flag/offset are reliable, keep last 10; debug images are best effort, keep last 1. Explorer detection input is reliable, keep last 10. Range/scan inputs use SensorDataQoS. Map, explorer status and mission completion use transient-local durability. Image output headers preserve the input image timestamp/frame.

**TF:** the estimator publishes `odom -> base_link`. Map/path use `odom`; scan extrinsics are applied by the controller. Evaluation transforms truth into the launch-local frame for display. Ground truth and SDF geometry are never inputs to the estimator, explorer or controller.

### Parameters

Controller parameters load from `config/controller.yaml` and are read during operation. `ros2 param set` accepts finite doubles within the allowed ranges; invalid types, NaN/infinity and out-of-range values are rejected. Estimator and sensor settings load from their YAML files at startup, except the DVL `enabled` switch used for the interruption test.

#### Controller (`maze_explorer`)

| Parameter | Default | Meaning | Allowed range / startup setting |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `forward_speed` | `0.28` | Forward exploration speed [m/s] | .01 .. .4 |
| `turn_speed` | `0.6` | Yaw-rate limit [rad/s] | .05 .. 1. |
| `safety_distance` | `0.1` | Clearance outside full body circle [m] | .05 .. .25 |
| `input_timeout` | `0.5` | Simulation-stamp freshness [s]; an additional 2 s steady-clock gate exists | .15 .. 2. |
| `lookahead` | `0.45` | Visible path lookahead [m] | .25 .. .8 |
| `heading_kp` | `1.8` | Path yaw feedback gain [1/s] | .1 .. 4. |
| `target_kp` | `0.65` | Image offset yaw feedback gain [rad/s] | .1 .. 2. |
| `target_distance` | `1.0` | Desired camera-to-panel distance [m] | .8 .. 1.2 |
| `distance_tolerance` | `0.2` | Completion distance tolerance [m] | .05 .. .25 |
| `center_tolerance` | `0.08` | Normalized image horizontal completion tolerance | .02 .. .1 |
| `hold_duration` | `5.0` | Continuous completion hold [s] | 5. .. 20. |
| `target_timeout` | `1.5` | Fresh valid detection maximum age [s] | .2 .. 2. |
| `bottom_clearance` | `0.3` | Minimum floor clearance from bottom sensor [m] | .1 .. .7 |
| `reacquire_timeout` | `8.0` | Maximum target absence before exploration resumes [s] | 1. .. 20. |
| `lateral_gain` | `0.6` | Lateral wall-response gain [1/s] | 0. .. 2. |
| `lateral_limit` | `0.12` | Lateral centering limit [m/s] | .01 .. .2 |
| `lateral_range` | `1.0` | Wall-response activation range [m] | .5 .. 1.5 |
| `lateral_deadband` | `0.02` | Opposing wall-force difference deadband [m] | 0. .. .1 |
| `safety_horizon` | `0.6` | Swept-command check horizon [s] | .2 .. 1.5 |
| `recovery_speed` | `0.06` | Escape speed [m/s] | .01 .. .12 |
| `sweep_speed` | `0.4` | Full camera-sweep yaw limit [rad/s] | .05 .. .6 |
| `approach_gain` | `0.3` | Visual range-to-speed gain [1/s] | .05 .. 1. |
| `approach_speed` | `0.12` | Target forward approach limit [m/s] | .01 .. .2 |
| `reverse_speed` | `0.08` | Target backward limit [m/s] | .01 .. .12 |
| `search_amplitude` | `0.4` | Reacquisition angular amplitude [rad] | .1 .. .7 |
| `search_frequency` | `1.4` | Search phase frequency [rad/s] | .2 .. 2. |
| `search_gain` | `1.5` | Reacquisition yaw gain [1/s] | .1 .. 3. |
| `search_speed` | `0.3` | Reacquisition yaw limit [rad/s] | .05 .. .5 |

#### EKF (`state_estimator`)

| Parameter | Default | Meaning | Allowed range / startup setting |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `rate` | `50.0` | Publication rate [Hz] | — |
| `calib_time` | `5.0` | Stationary startup calibration [s] | — |
| `sensor_timeout` | `2.0` | Sensor dropout threshold [s] | — |
| `use_mag` | `True` | Enable magnetic heading updates | — |
| `use_accel` | `True` | Enable accelerometer prediction | — |
| `gyro_noise` | `0.005` | Gyro process noise stddev [rad/s] | — |
| `gyro_bias_walk` | `1e-05` | Gyro-bias random walk [rad/s/sqrt(s)] | — |
| `accel_noise` | `0.05` | Acceleration process stddev [m/s²] | — |
| `vel_walk` | `0.05` | Unmodelled velocity walk [m/s/sqrt(s)] | — |
| `dvl_noise` | `0.01` | DVL measurement stddev [m/s] | — |
| `mag_noise` | `0.02` | Magnetic heading measurement stddev [rad] | — |
| `p0_pos` | `0.0001` | Initial position stddev [m] | — |
| `p0_yaw` | `0.005` | Initial yaw stddev [rad] | — |
| `p0_vel` | `0.02` | Initial velocity stddev [m/s] | — |
| `p0_gyro_bias` | `0.0005` | Initial gyro-bias stddev [rad/s] | — |
| `odom_frame` | `odom` | Odometry frame name | — |
| `base_frame` | `base_link` | Vehicle frame name | — |

#### Range conversion (`range_sim`)

| Parameter | Default | Meaning | Allowed range / startup setting |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `sensors` | `['front', 'left', 'right', 'bottom']` | Converted acoustic sensor names | — |

#### Velocity source (`dvl_sim`)

| Parameter | Default | Meaning | Allowed range / startup setting |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `cmd_vel_topic` | `/cmd_vel` | Source of held synthetic velocity | — |
| `rate` | `10.0` | Publication rate [Hz] | — |
| `noise_stddev` | `0.01` | Velocity Gaussian noise stddev [m/s] | — |
| `bias_x` | `0.005` | Constant forward velocity bias [m/s] | — |
| `bias_y` | `-0.003` | Constant lateral velocity bias [m/s] | — |
| `enabled` | `True` | Enable velocity publishing; supports live dropout test | — |
| `seed` | `0` | RNG seed; 0 selects random_device | — |

#### Raw integration (`raw_odometry`)

| Parameter | Default | Meaning | Allowed range / startup setting |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `dvl_timeout` | `2.0` | Raw velocity age limit [s] | — |

### EKF algorithm

The state is `[x, y, yaw, vx_body, vy_body, gyro_bias]`. Position and yaw start at zero in the local `odom` frame, independently of the world start pose.

1. **Calibration:** keep the vehicle stationary for 5 s; estimate gyro, acceleration and DVL constant biases and the magnetic reference. Explorer waits for filtered odometry during this period.
2. **Prediction:** integrate `p_dot = R(yaw) * v`, `yaw_dot = gyro_z - gyro_bias`, `vx_dot = ax + yaw_dot * vy` and `vy_dot = ay - yaw_dot * vx`. Gyro bias follows a random walk.
3. **Covariance:** propagate with the process Jacobian and configured process noise.
4. **DVL correction:** update body vx/vy after removing the calibration bias.
5. **Magnetic correction:** update relative yaw; cross covariance also allows correction of correlated state error.
6. **Measurement update:** use the Joseph covariance form. Configured standard deviations are squared to construct noise covariances.
7. **Publishing:** emit filtered position, orientation, velocity, pose/twist covariance and TF at nominal 50 Hz.
8. **Sensor loss:** after 2 simulation seconds without a previously received sensor, log a warning and suspend that measurement update. Other inputs continue; returning measurements are used automatically.

There is no absolute position measurement, so residual velocity bias can accumulate into position drift.

### Exploration and visual tracking algorithm

1. **Wait for sensors:** require advancing odometry/scan timestamps and sufficient bottom clearance. Simulation-time freshness and a steady-clock progress guard prevent motion on frozen input.
2. **Build the map:** integrate range beams into a 40×40 m, 0.125 m occupancy grid using buffered odometry matched within 100 ms. Ray interiors become free and endpoints occupied; occupied updates win within the same scan.
3. **Select a frontier:** search reachable known free space for a boundary with unknown space. Retain the current goal instead of changing it every frame.
4. **Plan:** use Dijkstra with wall-clearance cost, footprint inflation and no diagonal corner cutting. Inflation includes the 0.358 m body circle, safety clearance and 0.089 m grid margin.
5. **Track the path:** align heading first, then follow the lookahead point. Drop passed path points. Balance left/right ring forces with a deadband to avoid side-switching near corridor centre.
6. **Check safety and progress:** test every command against a swept footprint. Apply slow lateral/backward recovery only when surrounding clearance permits. A goal without 0.10 m progress for 18 s is rejected temporarily for 45 s.
7. **Acquire the target:** stable Week 2 detections take priority over exploration. Convert image offset to an odom-frame bearing using image-acquisition-time yaw, then compensate for subsequent vehicle rotation.
8. **Approach:** use known panel height (0.48 m) and bbox height to estimate distance. Cross-check against front range before accepting the target distance. World target coordinates are not supplied to control.
9. **Handle detection loss:** stop translation during short gaps; if loss persists, search around the last image-derived bearing. Resume exploration after the 8 s reacquisition timeout. Map exhaustion triggers a bounded camera sweep; `EXPLORED_NO_TARGET` is a failed search.
10. **Complete:** with normalized horizontal error `|x| <= 0.08` and camera-target distance `1.0 +/- 0.20 m`, enter `HOLD_TARGET` and command zero motion. Explicit missing detections or images older than 1.5 s reset the hold; fresh range/heading checks continue between images. Require a confirming image spanning the end of at least 5 s before latching `/mission/complete=true` and `COMPLETE`.

The configured target tolerances are tighter than the assignment's `|x| <= 0.1` and `1.0 +/- 0.25 m`. Global coverage or shortest-route optimality is not guaranteed by the frontier heuristic.

### Maze layouts

Both layouts have a closed outer boundary at x/y = ±6.1 m and walls covering z = -2..0 m. The corridor-centre pitch is 2.5 m; typical clear corridor width is 1.5 m, exceeding twice the 0.54 m body width/length bound. Wall positions and target coordinates below describe the evaluation scene only: they are not loaded by the navigation algorithm.

Measured top views below are sampled directly from SDF collision geometry at z = -1 m. Each character step is 0.5 m in x/y. `#` = wall, `.` = open sample, `S` = start, `T` = red target, `N` = near-red distractor, `B` = blue distractor. Object markers show the nearest sample; their exact positions follow in the table.

**Maze A**

```text
  6.0 #########################
  5.5 #.B.##........##........#
  5.0 #...##........##.......T#
  4.5 #...##........##........#
  4.0 #...##...##...##...######
  3.5 #...##...##...##...######
  3.0 #..................######
  2.5 #..................######
  2.0 #..................######
  1.5 #...#####################
  1.0 #...#####################
  0.5 #...#####################
  0.0 #...#####################
 -0.5 #...#####################
 -1.0 #...#####################
 -1.5 #...#####################
 -2.0 #..................######
 -2.5 #..................######
 -3.0 #..................######
 -3.5 ################...######
 -4.0 ################...######
 -4.5 #.......................#
 -5.0 #.S....................N#
 -5.5 #.......................#
 -6.0 #########################
      -6          0           6  x [m]
```

**Maze B**

```text
  6.0 #########################
  5.5 #.......................#
  5.0 #B......................#
  4.5 #.......................#
  4.0 ######...############...#
  3.5 ######...############...#
  3.0 ######...#######........#
  2.5 ######...#######........#
  2.0 ######...#######........#
  1.5 ######...#######...##...#
  1.0 ######...#######...##...#
  0.5 #........##.............#
  0.0 #T.......##.............#
 -0.5 #........##.............#
 -1.0 ###########...###########
 -1.5 ###########...###########
 -2.0 ###########...###########
 -2.5 ###########...###########
 -3.0 ###########...###########
 -3.5 ###########...###########
 -4.0 ###########...###########
 -4.5 #..................######
 -5.0 #.S...............N######
 -5.5 #..................######
 -6.0 #########################
      -6          0           6  x [m]
```

| Maze | Marker | x [m] | y [m] |
| :--- | :--- | ---: | ---: |
| a | S | -5 | -5 |
| a | T | 5.65 | 5 |
| a | N | 5.65 | -5 |
| a | B | -5 | 5.65 |
| b | S | -5 | -5 |
| b | T | -5.65 | 0 |
| b | N | 3.15 | -5 |
| b | B | -5.65 | 5 |

A separate evaluation-only corridor-centre graph sampled at 2.5 m pitch finds one independent cycle, four dead ends and four junctions in each maze. Its shortest centre route is 35 m with six turns; the target is not initially visible. These sampled graph measurements do not prove the exact continuous shortest path or every corridor-width extremum. The controller reads neither this graph nor the layout table.

### Evaluation

The evaluation node compares ground truth with timestamp-interpolated raw and filtered odometry in the launch frame. It does not fit trajectories to remove drift. It measures task success, simulation completion time, contacts/SAT collision episodes, traveled path, position RMSE, final position/yaw errors, final target-surface distance and projected/detected centering error. A true mission message must also pass an independent continuous 5 s target-geometry check with FOV and occlusion validation. Multiple publishers invalidate a run; stale estimates are not extrapolated. Events less than 0.25 s apart may merge into one collision episode.

```bash
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal evaluate:=true run_id:=a_normal_1
# After completion, stop this launch before starting another.
ros2 launch up_week3 week3.launch.py maze:=b lighting:=dim x:=-4.9 yaw:=0.15 evaluate:=true run_id:=b_dim_2
ros2 run up_week3 plot_results.py /tmp/week3_results
```

Final recorded set: `20261203_175242`. Each maze has two normal and two dim runs. Repetition 1 starts at (-5, -5, yaw=0); repetition 2 at (-4.9, -5, yaw=0.15 rad). Results below are actual Gazebo measurements, separate from native geometric tests.

| Run | Success | Time [sim s] | Collisions | Path [m] | EKF RMSE [m] | Raw RMSE [m] | EKF final pos [m] / yaw [rad] |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| a_normal_1 | yes | 161.528 | 0 | 33.16 | 0.0482 | 0.9962 | 0.0702 / -0.0033 |
| a_normal_2 | yes | 173.136 | 0 | 35.54 | 0.0544 | 1.2098 | 0.0500 / -0.0006 |
| a_dim_1 | yes | 164.772 | 0 | 36.09 | 0.0531 | 1.7263 | 0.0987 / -0.0003 |
| a_dim_2 | yes | 171.976 | 0 | 35.92 | 0.0489 | 1.4626 | 0.0887 / -0.0013 |
| b_normal_1 | yes | 157.456 | 0 | 32.38 | 0.0617 | 0.8730 | 0.0544 / 0.0012 |
| b_normal_2 | yes | 146.120 | 0 | 32.27 | 0.0431 | 0.7276 | 0.0430 / 0.0022 |
| b_dim_1 | yes | 148.448 | 0 | 32.97 | 0.0665 | 1.0282 | 0.0435 / 0.0001 |
| b_dim_2 | yes | 161.776 | 0 | 32.67 | 0.1145 | 0.3485 | 0.0922 / -0.0001 |

| Run | Raw final pos [m] / yaw [rad] | Target distance [m] | Projected / detected x | Verified hold [s] |
| :--- | :--- | ---: | :--- | ---: |
| a_normal_1 | 1.8953 / 0.3176 | 1.1917 | 0.0724 / 0.0766 | 6.372 |
| a_normal_2 | 2.1832 / -0.3167 | 1.1825 | 0.0705 / 0.0734 | 9.252 |
| a_dim_1 | 3.2021 / -0.4482 | 1.1801 | 0.0733 / 0.0766 | 10.764 |
| a_dim_2 | 2.5727 / 0.4020 | 1.1804 | 0.0715 / 0.0750 | 16.056 |
| b_normal_1 | 1.3836 / -0.3025 | 1.1890 | 0.0751 / 0.0781 | 7.704 |
| b_normal_2 | 0.9721 / 0.3190 | 1.1843 | 0.0733 / 0.0750 | 10.512 |
| b_dim_1 | 1.4105 / -0.2988 | 1.1862 | 0.0737 / 0.0766 | 7.812 |
| b_dim_2 | 0.5311 / 0.1775 | 1.1853 | 0.0741 / 0.0781 | 8.280 |

**Baseline total:** 8/8 success (100%), zero collisions, mean completion time 160.65 simulation seconds. Mean per-run position RMSE is 0.0613 m for EKF and 1.0465 m for raw odometry. EKF RMSE is lower in every run; every final position error is below 3% of traveled path (worst ratio 0.282%). All runs finish within 600 simulation seconds. These values describe this measured run set, not a guarantee for every noise realization.

#### DVL interruption

```bash
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal evaluate:=true dropout:=true run_id:=dropout
```

The extra node sets `/dvl_sim enabled=false` at simulation time 60 s and restores publishing at 65 s. Parameter events verify the five-second interruption. The estimator logs missing data after 2 s, continues with the remaining inputs and resumes velocity updates when measurements return. This run is excluded from the eight-run baseline aggregate.

| Window | Samples per source | EKF position RMSE [m] | Raw position RMSE [m] |
| :--- | ---: | ---: | ---: |
| 55–60 s, before | 139 | 0.0249 | 0.2702 |
| 60–65 s, DVL absent | 139 | 0.0329 | 0.6247 |
| 65–70 s, after recovery | 139 | 0.0408 | 1.1880 |

The dropout run succeeded at 171.232 s with zero collisions and 36.004 m traveled. Whole-run EKF/raw RMSE was 0.0352/1.8119 m; EKF final position error was 0.0297 m. Velocity recovery does not instantly remove accumulated position error because there is no absolute position correction. The window comparison is one noisy experiment, not a matched counterfactual test.

### Demo commands

Run inspection commands in a terminal with the same ROS domain and sourced workspace as the launch:

```bash
ros2 node list
ros2 topic echo /up/heartbeat --once
ros2 topic hz /camera/image_raw
ros2 topic hz /odometry/filtered
ros2 topic echo /vision/target_offset --once
ros2 topic echo /explorer/status --qos-durability transient_local
ros2 topic echo /mission/complete --qos-durability transient_local

# Valid live change and an intentionally rejected value:
ros2 param set /maze_explorer forward_speed 0.20
ros2 param set /maze_explorer forward_speed -1.0
```

Optional Docker host commands (container `upauv-perf`, GUI access required):

```bash
python3 outputs/visual_session.py
# In another HOST terminal:
python3 outputs/visual_session.py --status
# Stop the visual launch with Ctrl+C before the complete test matrix:
python3 outputs/run_week3_benchmarks.py
```

The visual helper restarts the container, copies/builds Week 2/3, assigns an isolated session, starts Gazebo/RViz and displays previous-week messages, warnings and `MISSION COMPLETE: True`. Full launch output and separate previous-week logs are preserved. `--status` reports publishers, mission state and detection-delivery rate/gaps. The benchmark helper restarts between eight baseline runs plus the separate dropout test. It does not require a second ROS launch inside Docker.

Native checks, without ROS:

```bash
python3 -m unittest discover -s src/up_week3/tests -p 'test_metrics.py' -v
python3 src/up_week3/tests/run_navigation_tests.py
```

### Problems and limitations

Multiple sessions previously mixed clocks, commands and estimates; isolated ROS domains and Gazebo partitions prevent that cross-session traffic. Balanced lateral response and deadband reduced side-switching. Delayed detections repeatedly reset the short completion timeout; buffered timestamp matching, heading compensation, adjusted image QoS and the 1.5 s target freshness limit resolved the recorded target-hold failure. Completion now needs a confirming image at the end of the hold.

Remaining limitations include accumulated localization drift, a heuristic frontier policy, command-derived velocity that cannot measure slip, collision-episode merging, and an evaluator limited to axis-aligned box worlds. Sensor noise is synthetic. Independent runs on a new host/noise realization can vary. Screenshots and narrated demo are separate submission evidence; only the available maze A and RViz screenshots are currently included. Near-red rejection and the effect of a live parameter change must be shown in the demo.

### Sources and AI assistance

ROS 2 Humble, Gazebo Fortress and OpenCV official documentation were used. Exploration draws on Brian Yamauchi's *A Frontier-Based Approach for Autonomous Exploration* (CIRA 1997); lookahead tracking was informed by R. Craig Coulter's *Implementation of the Pure Pursuit Path Tracking Algorithm* (CMU-RI-TR-92-01). The implementation uses its own grid planner and heading/velocity controller.

OpenAI Codex assisted with implementation, debugging, test automation, evaluation, documentation and the Turkish report. The author must be able to explain the sensor model, EKF, planning/control logic and measurement results. Previous-week AI assistance is stated in the corresponding section.

</details>
