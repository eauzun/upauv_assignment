# Week 3 technical report — draft, measurements pending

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

**The final benchmark has not been executed with this evaluator. No final success
rate, collision claim or RMSE improvement is asserted below.** The user observed
one successful latest run, but that is not a substitute for the required matrix.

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
| a_normal_1 | pending | pending | pending | pending | pending | pending | pending |
| a_normal_2 | pending | pending | pending | pending | pending | pending | pending |
| a_dim_1 | pending | pending | pending | pending | pending | pending | pending |
| a_dim_2 | pending | pending | pending | pending | pending | pending | pending |
| b_normal_1 | pending | pending | pending | pending | pending | pending | pending |
| b_normal_2 | pending | pending | pending | pending | pending | pending | pending |
| b_dim_1 | pending | pending | pending | pending | pending | pending | pending |
| b_dim_2 | pending | pending | pending | pending | pending | pending | pending |

After running, insert summary.csv values and the comparison plots; discuss the
>=80% success target, zero contacts, fusion-vs-raw RMSE, and final drift below 3%
of traveled length. Add the dropout before/during/after error windows. Native
geometric tests cover both mazes and pass eight cases, but use ideal odometry and
geometric vision, so they are not counted as assignment performance measurements.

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
