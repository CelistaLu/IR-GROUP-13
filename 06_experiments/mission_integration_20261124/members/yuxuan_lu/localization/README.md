# B — Yuxuan Lu: localisation and target mapping

ROS 2 Jazzy components for measured-wheel odometry, integration with A's underground simulation, timestamped target-pose transformation, logging and offline evaluation.

## Update: 2 December 2026 — S1 SLAM settings

The default `slam.yaml` now uses the five reviewed S1 loop-closure parameters.
Scan/node spacing remains 0.05 m / 0.05 rad. Read
[SLAM_S1_VALIDATION.md](docs/SLAM_S1_VALIDATION.md) for the evidence, known
10–17 cm local-map tradeoff, blocked-scene scoring and remaining version handoff.
This configuration update is not a completed three-map system acceptance.

## Update: 16 November 2026

The three-map integration update adds scenario selection, explicit per-scene target inventories,
temporary observation markers and improved recording. Read [THREE_MAP_INTEGRATION.md](docs/THREE_MAP_INTEGRATION.md)
for commands, limitations and the A/B/C/D handoff checklist.

- A assets: unchanged `features/A_simulation` snapshot `9ca4ac3482d88f1f495f071b6e038f19c37c24ac`.
- B base: `92d9b05acce593fdc15b9d9184505b5247b2b4a4`.
- New validation: **56 offline tests passed**; Python syntax, package XML and shell syntax checked.
- The new ROS smoke tests and three-scene Gazebo runs have **not** been executed in the development environment, which has no ROS installation.
- Next steps: connect real detections, agree instance association with A/C, and validate autonomous missions.

## Historical runtime evidence: 13 November 2026

The initial implementation was pushed to `feature/b-localization` in commit `74a47d9`. It is a development milestone, not a completed autonomous inspection system.

The initial package was based on `IR-GROUP-13-features-A_simulation.zip`. Subsequent integration checks were performed by Yuxuan in Ubuntu 24.04 / ROS 2 Jazzy using the first branching world. These checks do not validate A's later maps or every module in this package.

| Check | Evidence and limitation |
|---|---|
| Offline tests | The initial development run passed 39 tests; see [test_results.txt](docs/test_results.txt). These are mathematical and structural tests, not Gazebo performance results. |
| Wheel odometry | Runtime output showed one `/odom` publisher, `wheel_odometry`, with `measured_wheel_odometry_ok`. One stationary velocity sample was zero. Accuracy and sustained stopping behaviour remain unmeasured. |
| SLAM and manual navigation | `slam_toolbox`, `controller_server` and `bt_navigator` reported active. RViz showed maps and successful manually selected goals. This is not autonomous frontier exploration. |
| RGB camera | Image messages were measured at approximately 5 Hz; CameraInfo reported 320 x 240 pixels. A sign was visible in rqt_image_view. This does not establish automatic detection accuracy. |
| Camera-to-map TF | After initial discovery warnings, `tf2_echo` continuously returned transforms with advancing timestamps. This verifies connectivity, not extrinsic calibration or image-time lookup under motion. |
| Timestamped mapper test | Yuxuan reported `OK` for `RosSmoke.test_timestamped_map_transform_and_missing_tf`, run separately from the simulation. It uses synthetic detections and a test transform. |
| Real detector integration | Pending. At the last check, `/inspection/detections` had zero publishers and one subscriber, `target_mapper`. |
| Target confirmation, display and mission evaluation | Pending integration with A and C. There is no completed confirmed-target RViz marker publisher in this version. Paired mission experiments and target-position accuracy evaluation are still to be run. |

The full build transcript and new runtime logs are not included in the original `test_results.txt`; do not describe that file as evidence for all the checks above. Preserve logs and screenshots with the tested revision for subsequent runs.

## Components and responsibilities

| Component | Input and output | Purpose |
|---|---|---|
| `core.py`, `wheel_odometry.py` | Measured `/joint_states` to `/odom` and `odom -> base_footprint` | Differential-drive integration, velocity, approximate covariance and timestamp/discontinuity checks |
| `integration.py`, launch file | A's world and robot to an integrated simulation | Isolate Gazebo's built-in odometry/TF and provide consistent sensor bridges and optical frames |
| `slam.yaml` | Laser scans and odometry to map and `map -> odom` | Configure the existing slam_toolbox library; SLAM is not implemented from scratch here |
| `target_mapper.py` | Camera-relative target pose to map-frame observation | Use TF at the image acquisition time, with bounded waiting and explicit rejection |
| `trace_recorder.py` | Odometry, map and mapped observations to CSV | Exact-time TF retry, explicit invalid rows, scenario metadata and clean log closure; known area is not truth coverage |
| `observation_markers.py` | Mapped observations to MarkerArray | Temporary orange previews labelled unconfirmed; no inspection counting |
| `evaluation.py` | Confirmed records, offline truth and independent alignment to scores | Evaluate target position error, class correctness and missed targets; not complete mission scoring |

A supplies perception and camera-relative target poses. C owns exploration, multi-frame confirmation, instance association, unique-target counting and mission termination. D coordinates reproducible system tests and statistics; each developer remains responsible for module tests. B's mapped observations are not confirmed inspection records.

Read the [interface contract](docs/INTERFACES.md), [acceptance plan](docs/ACCEPTANCE.md) and [review of the initial A snapshot](docs/A_REVIEW.md).

## Build

Keep A's `members/sheng_lin/simulation/` directory alongside `members/yuxuan_lu/localization/`. The three-map integration branch includes the pinned A subtree; the older B-only branch does not. Do not overwrite a teammate's newer files with an old ZIP.

From the submission repository root, enter the packaged localisation workspace.

```bash
cd 06_experiments/mission_integration_20261124/members/yuxuan_lu/localization
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --base-paths src
source install/setup.bash
bash scripts/test_offline.sh
```

The environment must already provide colcon and rosdep. Offline tests also require NumPy and PyYAML; regenerating map-review plots requires SciPy, Matplotlib and Pillow. Run ROS nodes in the Ubuntu ROS environment, not macOS system Python. Keep complete build errors if a dependency fails.

### Synthetic ROS tests

Choose an unused ROS domain, separate from any running simulation. For example, if domain 113 is unused:

```bash
ROS_DOMAIN_ID=113 python3 scripts/ros_smoke.py
```

This runs wheel-message, timestamped-mapper, recorder and observation-marker tests. The two added recorder/marker tests still require execution under ROS Jazzy. To run only the mapper test used during the reported integration session:

```bash
ROS_DOMAIN_ID=113 python3 scripts/ros_smoke.py RosSmoke.test_timestamped_map_transform_and_missing_tf
```

Synthetic inputs verify specified code behaviour; they must not be included in real detector or mission results.

## Start a scenario

```bash
bash scripts/start_with_a.sh
```

Navigation is disabled by default. The launcher starts Gazebo, bridges, robot_state_publisher, custom odometry, SLAM, target_mapper and, by default, RViz. Do not run A's all-in-one launcher or a second robot_state_publisher alongside it.

Select `scenario:=branch`, `scenario:=loop` or `scenario:=blocked`. Branch spawns at `(-2, 0, 0.01)`; loop and blocked spawn at `(-4.5, 0, 0.01)`, all with yaw zero. Odometry starts at `(0, 0, 0)`. The runtime manifest contains IDs/classes and spawn poses, not ground-truth target positions.

In another terminal, from the same directory:

```bash
bash scripts/runtime_check.sh
```

Check named wheel positions and timestamps, a single `/odom` publisher, odometry diagnostics, active SLAM, map updates and the TF chain:

`map -> odom -> base_footprint -> base_link -> inspection_camera_link -> inspection_camera_optical_frame`

Image and CameraInfo should use the optical frame and a common simulation time source. Check actual images and target visibility, not just topic existence. The runtime checker intentionally times out a continuously running `tf2_echo`; investigate other failed checks.

### Manual navigation and recording

Stop the previous integrated launch before starting a new run:

```bash
bash scripts/start_with_a.sh navigation:=true record:=true run_id:=b_pilot_001
```

Use a new run ID for each recorded run; existing result directories are not overwritten. First test a short reachable goal, cancellation and stopping. These are manual navigation checks; C must supply autonomous exploration. The reported initial manual-navigation session did not enable recording, so it is not a complete recorded experiment.

Thresholds in this package are pilot values. Validate and freeze them before paired experiments.

### RViz rendering and camera viewing on UTM

During the reported UTM session, RViz encountered an `indexed_8bit_image` shader error and a black map display. A separately restarted RViz recovered using software rendering. This is a workaround observed in that session, not a universal fix.

After closing only the failed RViz instance, keep the simulation running and execute:

```bash
LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d ../../sheng_lin/simulation/config/utm_nav.rviz --ros-args -p use_sim_time:=true
```

Use a separate image viewer if the RViz Image display is unstable:

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/inspection_camera/image`; refresh the topic list if necessary. If the package is absent, install `ros-jazzy-rqt-image-view`. An image viewer showing a sign does not mean a detector has recognised it.

## Connect real perception

A publishes `g13_interfaces/msg/SignDetection` on `/inspection/detections`. See [INTERFACES.md](docs/INTERFACES.md) for required fields. The current signs are coloured graphics, not ArUco markers.

The mapper expects a metric pose relative to the optical camera. A class label or 2D bounding box alone is insufficient. Agree who estimates pose from image corners, known board dimensions and camera calibration before integration.

The transform is evaluated at the image timestamp. Missing TF produces `valid=false`; do not substitute world ground truth or the latest transform to bypass a failure. C must confirm and associate repeated observations before counting targets. The new orange observation display is temporary and unconfirmed. A persistent confirmed-target display awaits the agreed C output contract.

The branch scene has three targets; loop and blocked each contain six instances (two per class). The launch selects the matching ID/class allowlist from `config/scenarios.yaml`. This supports the wire format, but does not solve visual instance identity. A and C must agree how repeated classes are associated without reading world ground truth. Blocked targets remain in the mission inventory even if their region is inaccessible.

## Algorithm notes

Wheel travel is `dl = r * delta_phi_left` and `dr = r * delta_phi_right`. Average travel is `ds = (dl + dr) / 2`; heading change is `dtheta = (dr - dl) / wheel_separation`. Integration follows a constant-curvature arc, with a stable straight-line limit as `dtheta` approaches zero.

Wheel error accumulates. Laser scan matching in SLAM corrects `map -> odom`; custom wheel odometry does not eliminate drift. The first-order wheel-noise covariance is an adjustable approximation, not a calibrated confidence interval.

Target pose composition is:

`T_map_target(t_image) = T_map_camera(t_image) * T_camera_target(t_image)`

A PnP translation describes the target relative to the camera, not the robot position or world ground truth. SLAM loop closure may change later map coordinates. This implementation preserves observation timestamps for subsequent processing; it does not optimise a global semantic map.

## Collaboration and provenance

The three-map update is on `feature/b-three-map-integration`, proposed for `feature/b-localization`. Build the same interface definitions across A, B and C. Do not introduce duplicate ROS package names or mix this string-ID interface with the earlier numeric-marker scaffold.

Use one canonical repository working copy for future edits. Changes made in a separate extracted simulation directory are not automatically included in Git commits. Exclude build/install/log outputs and large experiment recordings from source commits.

See [References and development record](docs/REFERENCES_AND_AI.md) for sources and the project disclosure.

