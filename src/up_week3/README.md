# up_week3 — autonomous maze task

Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, C++17 control/estimation and Python 3 evaluation.
The week 1/2 packages are required; their nodes are launched from those packages.
No Nav2, SLAM package or robot_localization is used. Ground truth and SDF geometry
are inputs only to evaluation/visualization, never to Navigation or StateEstimator.

## Build and run

From the workspace containing `src/up_week1`, `src/up_week2`, `src/up_week3`:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
# Use the SAME domain in every terminal, including RViz/evaluation.
export ROS_DOMAIN_ID=73
export IGN_PARTITION=up_week3_clean
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal
```

In Docker, enable the already configured host display/GPU access before launching.
`maze:=b`, `lighting:=dim`, `x:=-4.9 y:=-5.0 yaw:=0.15` need no code changes.
Default start is (-5,-5,-1) m, yaw 0 rad. Close the previous launch before another.
Each of `/cmd_vel`, `/odometry/filtered`, `/odometry/raw` must have one publisher.
Do not recursively copy a second `src` folder into the source tree. Build/install/log
folders are not source packages and must not be included in delivery.

Evaluation and visualization can start with the same launch:

```bash
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal evaluate:=true rviz:=true run_id:=a_normal_1
# Results default to /tmp/week3_results/a_normal_1 inside the container.
# Reuse a run_id only after archiving/removing its old result directory.
```

Launch arguments: `maze` a/b, `lighting` normal/dim, `x`, `y`, `z` (-1 m), `yaw`,
`spawn_delay` (6 wall s), `params_file` (detector YAML override), `evaluate` false,
`evaluation_dir` /tmp/week3_results, `run_id` manual, `rviz` false, `dropout` false.
Launch starts automatically. GUI tools may be separate. `dropout:=true` explicitly
runs the additional 60–65 simulation-second DVL-loss experiment.

## Vehicle, physics and sensors

The supplied model has a 0.54 x 0.47 x 0.25 m collision box, mass 12.5 kg and
principal inertias (0.19,0.36,0.44) kg m². It uses Gazebo VelocityControl rather than
physical thruster forces. Gravity is disabled; depth is fixed and propulsion
visuals are illustrative. This allows testing perception, estimation and planning
without tuning hydrodynamics; added mass, buoyancy, current and realistic thruster
dynamics were deferred. Commands are `/cmd_vel`, `geometry_msgs/msg/Twist`:
body-frame x forward and y left in m/s, z=0; angular.z is yaw rate in rad/s.

| Sensor | Rate | Noise/model | Role |
|---|---:|---|---|
| Forward camera | 10 Hz | RGB 640x480, FOV 1.22 rad, Gaussian sigma 0.015 normalized intensity | Week 2 target detection |
| IMU gyro z | 50 Hz | Gaussian sigma 0.005 rad/s; bias mean 0.002 rad/s, bias sigma 0.0005 | Prediction and raw yaw integration |
| IMU acceleration x/y | 50 Hz | Gaussian sigma 0.05 m/s² | Body velocity prediction |
| Command-derived DVL-like source | 10 Hz | sigma 0.01 m/s; biases +0.005/-0.003 m/s | Velocity correction; independent noisy raw odometry |
| Magnetic field x/y/z | 50 Hz | sigma 5e-7 T per axis | Relative yaw correction against startup reference |
| Front/left/right/bottom proximity | 15 Hz | five rays, 25° cone, 0.02–8 m, sigma 0.01 m | Near obstacles, target range and floor clearance |
| Horizontal range ring | 10 Hz | 360 beams, 0.05–8 m, sigma 0.01 m | Online map and full surrounding safety envelope |
| Contact sensor | 20 Hz | discrete simulator contact events | Evaluation only |

Noise values are synthetic simulation choices, not verified manufacturer specs.
They introduce visible velocity bias/drift while keeping centimetre-scale obstacle
noise smaller than the 0.1 m configured clearance. Use consistent SDF/config values
when changing them. The DVL-like source uses held velocity commands, not truth;
it cannot measure slip or collision-induced velocity changes. The magnetometer
improves gyro drift without truth orientation. IMU orientation fields are ignored.
The extra ring provides rear coverage needed for lateral/backward recovery.
The bottom sensor prevents motion without adequate floor clearance. 3D scanning
was omitted because these walls span sensing height and motion stays planar.

## Estimator

`StateEstimator` uses an EKF with state `[x,y,psi,vx_body,vy_body,bias_gyro]`.
A stationary five-second calibration estimates gyro/acceleration/DVL constant
biases and magnetic reference. The explorer waits for filtered odometry, so it
cannot command motion during calibration. State and yaw start at zero in odom,
independent of the world's launch pose.

Prediction: `p_dot=R(psi)*v`, `psi_dot=gyro_z-bias_gyro`,
`vx_dot=ax+(gyro_z-bias_gyro)*vy`, `vy_dot=ay-(gyro_z-bias_gyro)*vx`.
The gyro bias follows a random walk. F is the Jacobian of this process model.
DVL updates vx/vy after calibration-bias removal; magnetic field heading updates
psi relative to startup. Bias can be corrected through cross covariance.
Measurement corrections use the Joseph covariance form. `estimator.yaml` defines
process/measurement standard deviations and initial uncertainty. These are squared
when constructing Q/R; rate is 50 Hz. Odometry includes position, orientation,
velocity and pose/twist covariance. The estimator alone publishes `odom -> base_link`.
After 2 simulation seconds without a previously received sensor it warns and skips
that sensor; the next message restores it. Verify actual dropout behavior with
the dedicated experiment. There is no absolute position correction: residual bias
can still cause drift, especially during long stationary periods.

## Exploration and target tracking

The controller integrates ranges in a 40 x 40 m grid at 0.125 m resolution. Scan
poses are matched to buffered EKF stamps within 100 ms. Occupied endpoints win
over free rays within a scan, avoiding dense-ray clearing of thin walls.
Obstacle inflation uses the body's circumscribed 0.358 m radius, configured
clearance and 0.089 m grid margin. Dijkstra searches known free cells with a
near-wall penalty and no diagonal corner cutting. Persistent frontier goals avoid
per-frame target changes; passed path points are discarded before lookahead
tracking. A 0.1 m progress timeout (18 s) rejects a stuck region for 45 s.

Heading feedback aligns before advancing. Balanced lateral obstacle repulsion
with a deadband avoids side switching at corridor centre. Every command is checked
against a swept surrounding footprint. Slow holonomic recovery is permitted only
when insufficient clearance improves. A bounded full camera sweep follows map
exhaustion; `EXPLORED_NO_TARGET` is a failed search, not completion. Both simulation
stamp freshness and steady-clock progress gate control.

Week 2 detections acquire target tracking. Panel image height estimates range;
front range must agree before completion. Images are paired with estimated
odometry at their acquisition timestamps to compensate heading changes.
Image input uses reliable depth 5; detection input uses reliable depth 10.
Debug images use best effort depth 1. The final benchmark uses these settings and the 1.5 s target timeout.
Delivery remains host/load dependent; status diagnostics report callback and image ages. Short losses stop approach and scan
around the last image-derived bearing; only after `reacquire_timeout` does the
controller resume exploration. An explicit missing detection or an image older than `target_timeout` (1.5 s)
resets the hold timer. Bounded delivery gaps retain the hold while front range
and heading remain valid; completion requires a fresh image spanning the end
of the five-second interval.
Completion requires configured centering and distance tolerances for at least
five continuous seconds, then zero commands and latched `/mission/complete=true`.
No target world coordinate is used by this logic. Loops/coverage can still be
limited by drift and frontier heuristics; global route optimality is not claimed.

## Nodes, topics and TF

| Node | Inputs | Outputs |
|---|---|---|
| heartbeat_publisher/subscriber (week 1) | heartbeat | `/up/heartbeat` String |
| camera_monitor (week 1) | `/camera/image_raw` Image | terminal diagnostics |
| red_target_detector (week 2) | camera Image | `/vision/detections` Detection2DArray, `/vision/target_offset` PointStamped, `/vision/target_detected` Bool, `/vision/debug_image` Image |
| dvl_sim | `/cmd_vel` Twist | `/dvl/velocity` TwistWithCovarianceStamped |
| range_sim | `/acoustic/{front,left,right,bottom}` LaserScan | matching `_range` Range |
| raw_odometry | IMU, DVL-like velocity | `/odometry/raw` Odometry |
| state_estimator | IMU, magnetic field, velocity | `/odometry/filtered` Odometry, TF |
| maze_explorer | filtered odometry, range ring, front/bottom Range, detections | `/cmd_vel`, `/map` OccupancyGrid, `/explorer/path` Path, `/explorer/status` String, `/mission/complete` Bool |
| week3_evaluator (optional) | truth Odometry, raw/filtered Odometry, contacts, target offset, completion | evaluation paths and result files |

TF: `odom -> base_link`. The path/map use odom. Sensor scan extrinsics are applied
by the controller rather than relying on a TF tree of Gazebo-scoped frame names.
The evaluation truth path is transformed from world to the launch-local odom
frame; there is deliberately no truth TF feeding localization. RViz Image displays
do not need a camera-frame TF. `config/week3.rviz` shows map, estimated path, camera,
debug image and, when evaluation is enabled, raw and true paths.

## Parameters

See [parameter tables](docs/parameters.md) for every YAML default and meaning.
Controller parameters are dynamically read and validated for numeric type, finite
value and declared range. Estimator/sensor noise settings load at startup.

```bash
ros2 param set /maze_explorer forward_speed 0.20
ros2 param set /maze_explorer forward_speed -1.0  # must be rejected
ros2 param set /maze_explorer center_tolerance 0.09
```

## Maze plans

![Maze A](docs/maze_a_plan.png)
![Maze B](docs/maze_b_plan.png)

Axes and grid are metres. Green is the default start, red the true target, magenta
the near-red distractor, blue the different-colour distractor. Arena boundary walls
are at x/y ±6.1 m; the candidate's corridor grid pitch is 2.5 m, typical corridor
width 1.5 m (greater than twice the 0.54 m body length). Walls span z=-2..0 m.
The evaluation-only centre graph in `docs/maze_audit.json` finds one independent
cycle, four dead ends and four junctions in each layout; the sampled shortest
centre route is 35 m with six turns. These centre-graph measurements are not a
proof of the exact shortest continuous curve or all corridor-width extrema.
The algorithms do not read this graph. Models and collision geometries are in SDF.

## Benchmarks and delivery

`config/benchmark_runs.json` defines eight baseline runs: each maze has two normal
and two dim runs, with distinct launch position/yaw between repetitions. On the
host, `outputs/run_week3_benchmarks.py` (provided with the workspace) automates
these runs plus a separate dropout run; it is optional and is not needed by the
ROS package. Results are written by `evaluate_run.py` in every evaluated run.

```bash
ros2 launch up_week3 week3.launch.py maze:=b lighting:=dim x:=-4.9 yaw:=0.15 evaluate:=true run_id:=b_dim_2
ros2 launch up_week3 week3.launch.py maze:=a evaluate:=true dropout:=true run_id:=dropout
ros2 run up_week3 plot_results.py /tmp/week3_results
```

The evaluator measures sim-time completion, independently verified target hold,
collisions, true distance traveled, absolute raw/filtered position RMSE in the
launch frame, final position/yaw errors, true final target-surface distance and
both projected/detected centre errors. Contact episodes have a 0.25 s separation;
SAT box overlap provides an independent evaluation fallback. Missing samples are
not extrapolated and multiple publishers invalidate the run. Completion metrics
stop at the first true mission message. A geometry-verified hold, not the bool
alone, determines success. `plot_results.py` creates a path comparison and error
plot per run, summary CSV and aggregate JSON; dropout is excluded from baseline
success rate. DVL parameter events identify actual cut/resume times and separate
five-second pre-cut, outage and post-cut RMSE windows.

The dropout test sets `/dvl_sim enabled=false` for five **simulation** seconds and
restores it automatically. It must be explicitly enabled; ordinary evaluation
never changes control parameters. Targets: >=80% success, zero collisions, fusion
RMSE below raw and final position error below 3% of true path length. Do not count
native geometric regression runs as Gazebo assignment runs.

Native checks, without ROS:

```bash
python3 -m unittest discover -s src/up_week3/tests -p 'test_metrics.py' -v
python3 src/up_week3/tests/run_navigation_tests.py
```

See [delivery checklist](docs/delivery_checklist.md) and [Türkçe teknik rapor (PDF)](docs/Hafta_3_Teknik_Rapor.pdf).
The eight baseline Gazebo runs are now archived in `docs/results/`: 8/8 success,
zero collision episodes, every filtered RMSE below raw and every final position
error below 3% of traveled length. Mean run time is 160.65 sim seconds. The separately verified DVL experiment cut publishing for 60–65 sim seconds,
logged timeout and recovery, and completed without collisions. Its filtered
position RMSE before/during/after the cut was 0.0249/0.0329/0.0408 m; raw was
0.2702/0.6247/1.1880 m. See `docs/results/dropout` for metrics, graph and event log.
The final measurement set is `20261203_175242`: 8/8 baseline successes, zero
collisions, mean per-run filtered/raw position RMSE 0.0613/1.0465 m. The worst
filtered final error/path ratio is 0.282%. The separate DVL run completed in
171.232 simulation seconds with zero collisions and verified 60–65 s interruption.

### Report, data and previous-week compatibility

- [Turkish technical report, 3-page PDF](docs/Hafta_3_Teknik_Rapor.pdf)
- [Complete test metrics CSV: 8 baseline + 1 separate dropout](docs/hafta3_test_metrikleri.csv)
- [DVL before/during/after metrics CSV](docs/hafta3_dvl_kesinti_metrikleri.csv)
- [Baseline vector charts](docs/figures/hafta3_baseline_grafik.svg) and
  [dropout vector charts](docs/figures/hafta3_dropout_grafik.svg). The same folder
  contains full path/error CSV data; the dropout error panel displays 55–70 s.

The report details each sensor's consumer and purpose, EKF state/model,
calibration, occupancy-grid updates, frontier/Dijkstra planning, lookahead,
footprint safety, visual reacquisition and the completion hold. Left/right scalar
Range outputs are retained; active lateral/surrounding checks use ring beams.
Contact and ground truth are evaluation-only inputs.

`heartbeat_publisher`, `heartbeat_subscriber`, `camera_monitor` and
`red_target_detector` still run from their original packages. `/up/heartbeat`,
`/camera/image_raw`, `/vision/detections`, `/vision/target_detected`,
`/vision/target_offset` and `/vision/debug_image` remain available. Offset is
published only when a target is detected. The optional host visual helper prints
previous-week node logs and sensor warnings, retains the complete `launch.log`,
and writes `previous_weeks.log`. It announces `MISSION COMPLETE: True` while
leaving Gazebo/RViz open until Ctrl+C. No second ROS launch should run alongside it.
The benchmark helper restarts the container between runs and preserves each log.

Two screenshots (maze A and RViz) are included in `docs/screenshots`. Complete
the separate four-screenshot evidence set and narrated 6–10 minute demo before
submission; near-red rejection and live parameter changes should be shown there.

Sources: ROS 2 Humble and Gazebo Fortress official documentation; Brian Yamauchi,
*A Frontier-Based Approach for Autonomous Exploration* (CIRA 1997); R. Craig
Coulter, *Implementation of the Pure Pursuit Path Tracking Algorithm*
(CMU-RI-TR-92-01, lookahead reference, not the exact curvature controller).
OpenAI Codex assisted with code, diagnostics, test harnesses, evaluation and docs;
previous-week assistance is declared in the workspace README. The candidate must
review, understand and explain the supplied implementation and design decisions.
