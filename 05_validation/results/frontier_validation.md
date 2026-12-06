# Frontier exploration and Baseline validation

Date: 2026-11-14. Scene: A's underground_branch_signs. Environment: local WSL Ubuntu 24.04, ROS 2 Jazzy, Gazebo, Nav2, slam_toolbox. Exploration did not use target detection or preset target coordinates.

## What was done

Implemented online-map frontier extraction, clustering, safety-distance and connectivity filtering, candidate scoring, Nav2 path pre-checks and a sequential navigation test loop. A separate state machine and the Baseline/Proposed strategy classes were not implemented; here Baseline is only tested with the rule "select a new goal after the goal arrives/fails/times out".

8 algorithm unit tests passed, covering a known room, an unknown map, traversable candidate points, unreachable partitions, a rotated map origin, the robot standing in an obstacle, deterministic ordering, and filtering of spurious frontiers along walls.

## Kept test results

| Run | Content | End reason | Succeeded/failed/cancelled | Odometry distance | Known map area |
| --- | --- | --- | --- | --- | --- |
| frontier_run1 | First version, spurious frontiers along walls not filtered | 180 s time budget | 9 / 6 / 1 | 16.43 m | 2.91 → 15.71 m² |
| frontier_run2 | Launch attempt of the fixed version, planner lifecycle response timed out | startup_not_ready | No goal sent | About 0 | Exploration effect not counted |
| frontier_run3 | Fixed version, brand-new separate scene | 180 s time budget | 14 / 4 / 1 | 27.07 m | 2.95 → 19.87 m² |

In both valid runs, no new goal was sent before the previous navigation goal ended/was cancelled (0 overlaps in the event audit). This is not a comparison experiment between the two strategies, and no statistically significant improvement can be inferred from these two trial runs.

## Motion and accuracy checks of the fixed version

- The motion distance recorded by separate Gazebo ground truth is about 27.18 m; odometry about 27.07 m, showing that the robot really moved.
- 179 pose samples matched by simulation time: position RMSE 0.02765 m, maximum error 0.09583 m.
- Distance from 619 observed occupied cells to the scene walls: median 0.02381 m, 95th percentile 0.03381 m, all within 0.10 m.
- The share of free cells inside walls (with a 0.05 m inward margin for cell error) is 0.
- The navigation cancellation at the time limit was acknowledged; a subsequent single /odom reading showed every component of linear and angular velocity at 0. A single stop reading is not proof of long-term standstill or collision monitoring.

Interpretation: the walls and motion trajectory observed in this round initially agree with ground truth. The test used a fixed spawn alignment world_x=map_x-2, world_y=map_y, without fitting the map to reduce error. The matching time tolerance is 0.3 s; the results include the effect of time differences. The wall error is a one-way error over observed areas and does not measure recall of all walls or whole-map coverage. 0.10 m is only the threshold used for this summary, not an acceptance criterion frozen by the group.

## Unresolved issues

4 navigation goals hit map→odom transform time extrapolation errors (Nav2 error_code=102); the existing 0.5 s controller tolerance still cannot fully avoid them. This round recorded the failure and went on to select goals, without fixing the whole TF chain. The SLAM/controller timestamp and scheduling issue needs to be located later.

Ending at the 3-minute limit does not mean the whole map was completed. The filtering rules may ignore narrow or very small boundaries; the scoring is heuristic and needs later tuning. There is currently no separate mission state machine, full recovery mechanism, Proposed, camera sweep or link with target registration. This round only validated the existing odometry in A's scene, not B's custom odometry.

## Files

- [Metrics of the fixed version](frontier_run3/evaluation.json)
- [Plots of the fixed version](frontier_run3/validation.png)
- [Events and trajectory of the fixed version](frontier_run3/run.json)
- [Simulation log](frontier_run3/simulation.log)
- [Metrics of the first version](frontier_run1/evaluation.json)
- [Launch failure record](frontier_run2/run.json)
- [Run instructions](../../03_src/frontiers/README.md)

The tests used domains 89/90 and separate Gazebo partitions. After testing, this round's separate scenes were shut down; the original domain-88 scene was not modified.
