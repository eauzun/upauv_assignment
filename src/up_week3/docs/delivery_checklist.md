# PDF compliance and remaining evidence

Statuses below distinguish source implementation from a measured Gazebo result.
The PDF is the authority for the assignment; this checklist is a working audit.

| Requirement | Source status | Evidence still required |
|---|---|---|
| Ubuntu 22.04, Humble/Fortress; prior packages retained | Implemented | Record installed versions in final report |
| Own filter, explorer, planner and controller; no truth input | Implemented; source reviewed | Explain code and show runtime graph |
| Vehicle visual/collision/mass/inertia; fixed depth; command interface | Implemented/documented | Demo physical assumptions |
| Vehicle camera 640x480 10 Hz and prior vision outputs | Configured, previously observed | Frequency and debug screenshot in latest build |
| Noisy IMU, velocity with bias, range, extra sensors justified | Implemented/documented | Explain synthetic choices, not manufacturer claims |
| EKF >=20 Hz, covariance and odom -> base_link TF | Implemented; earlier 50 Hz observation | Current run frequency and TF check |
| Raw odometry, config/estimator.yaml, dropout/resume >2 s | Implemented | Verified 60–65 s DVL outage, timeout and recovery logs supplied |
| Two SDF mazes; normal/dim/start args; no prior map in algorithm | Implemented | Both maze/lighting modes with same binaries |
| Size/width/turns/dead ends/junction/loop, hidden goal/distractors | Models and plans supplied; centre-graph audit supplied | Review geometric extrema and real screenshots; graph audit is not full continuous proof |
| Autonomous start, collision avoidance, <=600 sim seconds, Path/Map | Implemented | Eight final scored Gazebo runs passed; native tests remain separate |
| Stable target approach, 5 s hold, loss/recovery, false target rejection | Implemented; latest user run succeeded | Independent evaluator hold/distance, near-red distractor shown without pursuit |
| Controller YAML, live parameter change, invalid-value rejection | Implemented incl. previously hardcoded motion gains | Show one valid and one rejected update during demo |
| Single launch, package dependencies, portable paths, RViz config | Implemented | Build on clean environment, inspect actual RViz displays |
| Evaluation: all PDF metrics, contacts, path/error graphs | Added | Final 20261203_175242 baseline/dropout metrics and plots archived |
| Eight runs: two normal + two dim per maze, differing starts | Run matrix and optional host automation supplied | Completed 8/8 baseline runs; all passed |
| >=80% success, zero collisions, RMSE improvement, final error <3% path | Criteria encoded in results | Met in all eight recorded baseline runs; see results |
| DVL five-second outage effect | Script/launch option and RMSE windows supplied | Completed verified 60–65 s cut/resume experiment |
| README: nodes/topics/TF/noise/filter/algorithm/parameters/plans | Completed | Candidate review and explanation |
| 2–3 page report | Turkish three-page PDF and measured final results supplied | Review the PDF before submission |
| Four screenshots | Two supplied (maze A and RViz) | maze A; maze B; target debug image; RViz truth+filtered path |
| 6–10 min narrated demo | Not recorded | Include uninterrupted autonomous run, dim run, distractor, dropout and parameter change |
| Accessible Git URL and delivery commit/tag | GitHub repository available | Use the final pushed commit as delivery revision |
| No build/install/log/temp files in delivery | Clean source bundle tooling/filtering | Verify final repository and archive |
| Sources and AI assistance disclosed | Included | Candidate reviews ownership and understands implementation |

## Suggested demo order (6–10 min)

1. Versions, package architecture, direct-velocity choice and fixed-depth assumption.
2. Model and sensor noise values; explain why magnetometer/ring were added.
3. EKF state, corrections and raw-vs-filtered graph.
4. One uninterrupted maze run (may be accelerated); show near-red rejection.
5. Target centering, range validation, completion hold and zero command.
6. Second maze and dim evidence; summarize the actual eight-run table.
7. Five-second DVL cut/resume; show warnings and error plot.
8. Live `forward_speed` update and rejection of a negative value; remaining limits.

## Before submitting

Run the native tests and actual ROS build. Save all eight result directories and
the separate dropout result, regenerate summary/plots, and fill the report.
Capture real simulator/vision/RViz screenshots; a diagram is not a screenshot.
Do not label archived diagnostic runs from older code as final benchmarks.
The source archive is not a replacement for an accessible Git repository URL.
