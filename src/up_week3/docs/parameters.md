# Parameter defaults and meanings

Controller values are runtime-readable; sensor and estimator settings load at startup.

## maze_explorer

| Parameter | Default | Meaning | Allowed controller range |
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

## state_estimator

| Parameter | Default | Meaning | Allowed controller range |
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

## range_sim

| Parameter | Default | Meaning | Allowed controller range |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `sensors` | `['front', 'left', 'right', 'bottom']` | Converted acoustic sensor names | — |

## dvl_sim

| Parameter | Default | Meaning | Allowed controller range |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `cmd_vel_topic` | `/cmd_vel` | Source of held synthetic velocity | — |
| `rate` | `10.0` | Publication rate [Hz] | — |
| `noise_stddev` | `0.01` | Velocity Gaussian noise stddev [m/s] | — |
| `bias_x` | `0.005` | Constant forward velocity bias [m/s] | — |
| `bias_y` | `-0.003` | Constant lateral velocity bias [m/s] | — |
| `enabled` | `True` | Enable velocity publishing; supports live dropout test | — |
| `seed` | `0` | RNG seed; 0 selects random_device | — |

## raw_odometry

| Parameter | Default | Meaning | Allowed controller range |
|---|---|---|---|
| `use_sim_time` | `True` | Use ROS /clock | — |
| `dvl_timeout` | `2.0` | Raw velocity age limit [s] | — |
