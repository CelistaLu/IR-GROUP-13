# Interface negotiation table

All names, types, rates and thresholds are still to be negotiated. The data items in the table are only suggestions and do not represent existing ROS interfaces.

| Between | Data or control | Must be confirmed |
| --- | --- | --- |
| A → C | Target candidates, ID, camera-relative pose, detection time | Message type, validity flag, semantics of repeated detections |
| C ↔ A | Nav2 goals, cancellation, status feedback; motion control during sweeps and confirmation | Control ownership, cancellation acknowledgement, arrival/failure/timeout decisions |
| B → C | Map, estimated robot pose, TF health information | map/odom/base/camera frame names, time matching, map updates |
| B → C | Target map coordinates and transform validity | Target ID, detection time, transform time, handling of stale data |
| C → D | State, strategy switches, target registrations, termination reason | Log format, run ID, time base, responsibility for saving |
| D → C | required IDs, run budget, layout/start point/noise seed | Launch configuration and reproducible versions |

## Responsibility boundaries
A is responsible for visual perception, relative pose and Nav2 integration; B for odometry, SLAM/TF, target map coordinates and evaluation trajectories; C for exploration and mission logic; D for simulation, launchers, log validation and metric aggregation. How maps/images/trajectories are finally saved needs to be agreed jointly.

## Suggested target registration fields
ID, first confirmation time, map position, coordinate frame, number of valid observations, observation times, evidence index. The actual format is to be confirmed.
Run-time logic does not read ground truth; ground truth is used only for independent evaluation.
