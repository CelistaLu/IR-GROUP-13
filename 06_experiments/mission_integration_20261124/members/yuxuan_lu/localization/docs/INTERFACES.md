# Interface contract v0.2 — semantic equipment signs

This version follows the uploaded A branch (coloured ELECTRIC/VALVE/EXIT boards),
not the earlier unimplemented numeric-ArUco scaffold. A/B/C must build the same
`g13_interfaces` definition. Do not compile duplicate package names in one workspace.

| Producer → consumer | Topic/type | Contract |
|---|---|---|
| Gazebo bridge → B | `/joint_states`, sensor_msgs/JointState | Actual measured cumulative wheel radians, acquisition stamp, named left/right joints |
| Gazebo bridge → SLAM | `/scan`, LaserScan | `base_scan`, simulation clock |
| Gazebo bridge → A | `/inspection_camera/image`, Image | Optical frame, 320×240, 5 Hz |
| Gazebo bridge → A | `/inspection_camera/camera_info`, CameraInfo | Actual intrinsics and matching optical frame |
| B → Nav2/SLAM/C | `/odom`, Odometry + TF | `odom → base_footprint`, exactly one owner |
| slam_toolbox → navigation | `/map` + TF | `map → odom`; mapping mode; no AMCL or loaded map |
| A → B | `/inspection/detections`, SignDetection | See fields below |
| B → C | `/inspection/mapped_observations`, MappedObservation | Map pose at acquisition time, or explicit invalid reason |
| B → C/D | `/diagnostics`, DiagnosticArray | `g13/wheel_odometry` ERROR means not ready/fault/stale; C owns stop response |

## SignDetection

- `header.stamp`: original Image acquisition stamp, never callback time.
- `header.frame_id`: `inspection_camera_optical_frame` (x right, y down, z forward).
- `target_id`: scene-specific string from `config/scenarios.yaml`; branch uses `sign_electric`, `sign_valve`, `sign_exit`. Loop/blocked use six `loop_sign_*` IDs. An allowlist is not visual identity evidence.
- `class_label`: `ELECTRIC`, `VALVE`, `EXIT`, matching the selected inventory.
- `camera_pose`: physical board centre from image geometry/PnP, in metres, relative to optical camera.
- `camera_pose.orientation`: finite, nonzero quaternion from PnP rotation. Do not put an all-zero default.
- `reprojection_error_px`: actual corner reprojection RMS, not confidence or arbitrary zero.
- `valid`: detector's quality acceptance (B applies additional gates).
- `image_ref`: existing saved evidence reference. B requires it to be nonempty but cannot verify that A saved the file.

A can use corners at ±0.24 m × ±0.16 m around board centre to solve PnP.
Corner ordering and orientation must be agreed and tested; recover proper perspective corners, not just an axis-aligned bounding box.
If detection has only a class/bounding box, it is not yet sufficient for metric target localisation.
B's mapper has no image detector and never synthesises target position from known world placements.

## MappedObservation

`header` = image acquisition stamp with frame `map`; `observation_header` preserves camera stamp/frame.
`valid=false` means C must ignore map_pose (default zeros are not an estimate).
`image_ref`, class and ID pass through for audit. B queues TF for at most 0.4 simulation seconds;
image age limit is 1.0 s. No latest-TF fallback. These are pilot parameters, freeze after validation.
C must do multi-frame confirmation, unique-target recording, final acceptance time and mission stopping.
Repeated observations are intentional, not duplicate final target records.

## TF ownership

- slam_toolbox: `map → odom`.
- B wheel_odometry: `odom → base_footprint`.
- B's consistent robot description: base and sensor fixed links and moving wheel links.
- Gazebo built-in `/sim_internal/odom` and `/sim_internal/tf`: NOT bridged into ROS runtime.

A's SDF and B's minimal URDF differ intentionally in camera placement normalization;
verify physical sensor/TF consistency before using recorded position errors.
Do not start A's all-in-one launcher alongside B's launch.

## Faults, stops and reset

B does not publish cmd_vel. C/the final command arbiter must stop/cancel navigation on stale inputs
or odometry ERROR and must verify measured v/omega stay below chosen thresholds for a dwell period.
B will not republish stale odometry as fresh zero speed. Missing feedback must never count as a verified stop.
A reversed simulation clock, encoder discontinuity or oversized sample gap latches an odometry fault;
restart all run nodes with a new run ID. Automatic pose reset mid-mission is intentionally absent.
Paused simulation time is not elapsed mission time. C uses `/clock` for the mission timer.

## Offline evaluation

C exports one final accepted record per run-local instance to CSV:
`target_id,class_label,stamp,x,y,z,frame_id,image_ref`.
`target_id` is C's unique run-local string (for example `C_VALVE_1`), not a required
truth/model name. `stamp` is confirmation simulation time; frame is `map`, and
x/y/z refer to the measured board-face centre. Export final confirmed instances,
not every observation.

The evaluator defaults to offline one-to-one same-class/position matching after
independent world_from_map alignment. It retains the runtime ID and reports a
separate matched truth ID. Missing truth boards and unmatched extra predictions
remain explicit failures; duplicate runtime IDs and malformed records raise.
Wrong classes cannot pass the joint class/location score. Use `matching='id'`
(or CLI `--matching id`) only for the legacy fixed-ID contract.

D/B supply independent world_from_map alignment JSON (`x,y,z,yaw,method`) and a
frozen 3-D position tolerance shared by both strategies. Never fit alignment to
the target detections. All required truth boards remain in the denominator.
Target matching and truth access are offline only; runtime ID association remains
C's responsibility. This offline update does not change the mapper/marker
allowlists described above. See [runtime-ID evaluation](RUNTIME_ID_EVALUATION.md)
for matching, result fields, errors, and the remaining runtime interface work.

The evaluator does not determine mission success from positions alone: C/D must
also verify budget, termination, stop behaviour and evidence. Live known grid
area is not true traversable-map coverage.

## Observation preview and recorder update (16 November)

`/inspection/observation_markers` is `visualization_msgs/MarkerArray`. Orange markers
labelled `OBS ... (unconfirmed)` expire after five simulation seconds. They are not
C's confirmed records and must never drive success/counting. Invalid observations,
unknown ID/class pairs and non-increasing image stamps do not create/refresh previews.

`mapped_observations.csv` records valid and invalid mapper output, acquisition time,
receipt time, frame names and evidence reference. Invalid map coordinates are blank.
`poses.csv` preserves its previous columns and appends `invalid_reason`; consumers
must read by column name. Exact-time pose TF is retried for 0.4 simulation seconds,
with a bounded queue. A later available transform is evaluated at the original stamp,
not substituted as latest TF. Rows may complete out of order: sort by stamp offline.

Recording metadata `closed` only means the recorder shut down cleanly. It does not
mean the mission succeeded. An abrupt kill may leave `recording`, and clock reversal
marks the run invalid. C still owns termination reason and verified stopped state.
