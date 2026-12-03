# Week 3 technical report — measured baseline and dropout results

## System and design decisions

The system extends up_week1 and up_week2 on Ubuntu 22.04, ROS 2 Humble and Gazebo
Fortress. Prior heartbeat, image monitoring and red detection executables remain
in their original packages. week3.launch.py starts the world, model, bridges,
synthetic velocity source, range conversion, raw odometry, EKF and explorer.
The optional evaluation node sees truth but does not publish motion commands.
Its true trajectory is only for metrics and RViz comparison.

The vehicle is a planar, fixed-depth model with direct body velocity commands.
Its collision box is 0.54 x 0.47 x 0.25 m; mass is 12.5 kg. Gravity is disabled.
Real thruster forces, buoyancy and hydrodynamics would improve physical realism
but would also require additional model identification and tuning. Direct control
was chosen to keep the exercise focused on uncertain perception, fusion and
unknown-maze navigation. The command-derived velocity source cannot observe slip;
this limitation is explicit rather than interpreting it as a physical DVL.

The camera provides 640x480 images at 10 Hz. IMU and magnetic measurements run at
50 Hz. A 10 Hz synthetic body velocity measurement includes 0.01 m/s noise and
constant x/y biases. Directional proximity and a surrounding range ring measure
obstacles out to 8 m with 0.01 m Gaussian noise. The ring supports surrounding
collision checks and mapping; the downward sensor checks floor clearance.
The magnetic field constrains relative heading drift. A 3D scan was omitted
because motion is planar and walls cover the complete sensing height. Noise
settings are deliberately synthetic, not verified sensor-datasheet claims.

## Estimation, exploration and visual feedback

The EKF estimates x, y, yaw, body vx/vy and gyro bias. IMU rate and acceleration
predict the state. DVL-like velocity updates body velocity, while magnetic heading
updates yaw relative to the startup reference. A stationary startup calibration
estimates constant biases. The Jacobian propagates uncertainty and the Joseph form
is used in covariance correction. Odometry and odom-to-base_link TF are emitted at
50 Hz. Sensor timeouts skip unavailable measurements, log the interruption and
resume automatically when data returns. There is no absolute position update;
residual velocity bias can accumulate into position drift.

The explorer builds a 0.125 m occupancy grid from timestamp-matched scans and
filtered odometry. Within each scan, wall endpoints take priority over free rays.
Dijkstra selects an accessible unknown boundary with a wall-clearance penalty.
Robot-sized inflation and diagonal corner checks constrain valid routes.
Persistent frontier goals and passed-point removal avoid rapidly changing
lookahead targets. The controller rotates into alignment, follows visible path
points and balances lateral wall responses. Every command is checked against a
swept surrounding body footprint. A limited recovery motion increases clearance.

Several earlier failures were traced to permanent turn stops, discontinuous
selection of the strongest side-wall correction, and multiple ROS nodes sharing
one command/estimate topic. Isolated ROS_DOMAIN_ID and IGN_PARTITION values avoid
cross-run communication. A steady-clock freshness check handles frozen simulation
time. These diagnostic findings motivated explicit state reporting and publisher
checks in evaluation rather than relying only on a visually plausible trajectory.

Week 2 detections switch the controller to visual feedback. Horizontal image
error determines turning, and the known physical panel size provides a range
cross-check against the forward proximity sensor. A brief detection dropout stops
approach and searches around the last image-derived bearing, instead of returning
immediately to an old exploration goal. Five continuous seconds of valid centering
and distance are required for completion. Neither target world coordinates nor
world geometry are available to the controller.

## Measurement method and actual results

The eight real Gazebo baseline runs completed successfully: **8/8 (100%)**, zero
collision episodes, mean completion time 160.65 simulation seconds. Mean per-run
position RMSE was 0.0613 m for fusion and 1.0465 m for raw odometry. Every run had
lower fusion RMSE and final position error below 3% of traveled distance (worst
ratio: 0.282%). These results describe this eight-run set, not a general guarantee.
The archived machine-readable results and plots are in `docs/results/`.
The final run set is `20261203_175242`; earlier measurements are superseded.

A separate verified DVL experiment disabled the source at simulation time 60.000 s
and restored it at 65.000 s (five seconds). The estimator warned after two seconds,
continued with its other inputs and automatically resumed velocity corrections.
The run completed at 171.232 s with zero collisions. The earlier failed helper run
was excluded and preserved in diagnostics, not counted as a fault test.

The baseline plan contains two normal and two dim runs for each maze. Repetitions
vary initial position/yaw. The evaluator uses launch origin and timestamp
interpolation, without fitting away final drift. It computes true traveled length,
raw/filtered position RMSE, final position/yaw errors, time, true target-surface
range and image/projection centre errors. Contact and independent box-overlap
entry events are combined with a short episode gap. Multiple publishers invalidate
a run. Completion is independently checked against target geometry and a valid
five-second hold. An additional run disables velocity publishing for five
simulation seconds; parameter events identify the actual interruption window.

| Run | Success | Time | Collisions | True path | Filtered/raw RMSE | Final position/yaw | Target range/offset |
|---|---|---|---|---|---|---|---|
| a_normal_1 | yes | 161.528 s | 0 | 33.16 m | 0.048/0.996 m | 0.070 m / -0.0033 rad | 1.192 m / 0.072 |
| a_normal_2 | yes | 173.136 s | 0 | 35.54 m | 0.054/1.210 m | 0.050 m / -0.0006 rad | 1.183 m / 0.070 |
| a_dim_1 | yes | 164.772 s | 0 | 36.09 m | 0.053/1.726 m | 0.099 m / -0.0003 rad | 1.180 m / 0.073 |
| a_dim_2 | yes | 171.976 s | 0 | 35.92 m | 0.049/1.463 m | 0.089 m / -0.0013 rad | 1.180 m / 0.072 |
| b_normal_1 | yes | 157.456 s | 0 | 32.38 m | 0.062/0.873 m | 0.054 m / 0.0012 rad | 1.189 m / 0.075 |
| b_normal_2 | yes | 146.120 s | 0 | 32.27 m | 0.043/0.728 m | 0.043 m / 0.0022 rad | 1.184 m / 0.073 |
| b_dim_1 | yes | 148.448 s | 0 | 32.97 m | 0.067/1.028 m | 0.043 m / 0.0001 rad | 1.186 m / 0.074 |
| b_dim_2 | yes | 161.776 s | 0 | 32.67 m | 0.114/0.349 m | 0.092 m / -0.0001 rad | 1.185 m / 0.074 |

The baseline meets all listed performance targets in this run set. The valid
DVL test's five-second windows gave the following position RMSE values:

| Window | Fusion RMSE [m] | Raw RMSE [m] |
|---|---:|---:|
| 55–60 s, before cut | 0.0249 | 0.2702 |
| 60–65 s, DVL absent | 0.0329 | 0.6247 |
| 65–70 s, after recovery | 0.0408 | 1.1880 |

Fusion's error increased during the outage and stabilized after velocity updates
resumed. It did not immediately return to its earlier position error: no absolute
position measurement is available to remove accumulated displacement. Raw odometry
assumes zero velocity after its two-second timeout, losing traveled distance.
These windows come from one noisy trial, not matched counterfactual experiments.
The valid dropout run's whole-run filtered/raw RMSE was 0.0352/1.8119 m, with final
filtered position error 0.0297 m. See `results/dropout/comparison.png` and
`results/dropout/sensor_events.log` for the graph and cut/resume evidence.

Native geometric tests are separate and are not counted as Gazebo results.

## Limitations, remaining evidence and ownership

Drift can distort the map. The frontier heuristic is not an optimal-coverage proof,
and real detector latency/lighting can affect acquisition. Collision episode
counting can merge very brief separations. The evaluator's world parser currently
supports the axis-aligned box worlds delivered here and rejects rotated world
boxes rather than silently producing wrong metrics. Four real screenshots, a
6–10 minute narrated video and accessible repository commit/tag remain to be
added. Validate the RViz layout and the complete benchmark on the actual ROS build.

Sources include ROS 2 Humble/Gazebo Fortress documentation, Yamauchi's 1997 frontier
exploration paper and Coulter's 1992 lookahead-tracking report. OpenAI Codex assisted
with implementation, diagnostics, tests, evaluation and documentation. The author
must review the code and explain the decisions and limitations in the demo.
