# Interface contract version 0.1

These are proposed stable interfaces to unblock parallel work. A/B/C/D must verify
topic remaps against the actual robot before the first integration.

| Producer → consumer | Topic / type | Required behavior |
|---|---|---|
| D → B | `/joint_states`, sensor_msgs/JointState | Measured cumulative wheel angles, radians, named joints and acquisition stamp |
| D → A | `/camera/image_raw`, Image; `/camera/camera_info`, CameraInfo | Same calibrated optical frame and appropriate timestamps |
| D → SLAM | `/scan`, LaserScan | Valid scan frame and sensor QoS |
| A → B | `/inspection/detections`, g13_interfaces/SignDetection | Corners, ID, camera-relative pose, image stamp, quality and evidence reference |
| B → C | `/inspection/mapped_observations`, MappedObservation | Estimated map pose at observation time; invalid TF yields valid=false |
| C → D logger | `/mission/events`, MissionEvent | Ordered transition/end events with run_id and simulation time |
| C → D logger | `/mission/targets`, TargetRecord | Confirmed unique ID, estimated map pose, acquisition/confirmation timestamps |

Use sensor-data QoS for incoming sensor streams; use reliable depth-10 queues for
derived observations/events as a starting contract. Record acceptance only after
required evidence is saved. The publisher/subscriber implementations remain TODO.

## Frames and motion

SLAM publishes `map -> odom`; custom wheel odometry publishes `odom -> base_link`.
The robot description supplies fixed sensor transforms. Disable the simulator's
duplicate odom TF. Never use cmd_vel as measured wheel motion. D/B must resolve
wheel naming, encoder wrapping and left/right sign conventions.

A estimates the marker pose in the optical camera frame. B transforms at the image
timestamp; do not substitute latest TF on a failed historical lookup. C requires a
valid mapped observation and the agreed multi-frame confirmation before recording.
The camera/robot position is not the sign position. Preserve raw observation evidence
because later SLAM correction may leave an early record misaligned.

A/C must select a single motion command owner: Nav2 for transit, confirmation controller
for a bounded observation, stop logic for termination. Cancel and acknowledge navigation
before taking over; never let two nodes publish competing nonzero commands.

## Mission events and time

Proposed states: Explore, Observe, Confirm, Record, Resume, Finish.
Log `mission_started` once when inputs are ready and the mission begins; its stamp is t0.
Log `stop_triggered` once for final termination with one of:
`mission_complete_claimed`, `time_limit`, `frontier_exhausted`, `stalled`, `fault_abort`.
Log `stopped` when measured absolute linear/angular speeds satisfy frozen tolerances
for the required dwell period. A temporary confirmation halt is a separate event.
All stamps use simulation time; reject backward jumps within a run. Reset = new run ID.
Task elapsed time ends at stop_triggered; stop response ends at stopped. Neither
record alone proves evaluated success. Missing final records are incomplete runs.

## Ground truth boundary

Runtime sees required marker IDs and physical sizes, not target coordinates or truth maps.
Truth belongs only to the offline evaluator and evaluation traces. Use predefined
map-world alignment, not a fit based on the same targets being assessed.
