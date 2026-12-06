# TF fix and full Baseline exploration retest

Date: 2026-11-14. Scope: fix the TF time-coverage issue, rerun Baseline on the first branch map, and evaluate map coverage independently. Target detection, a separate mission state machine and the Proposed strategy were not included.

## Problem and changes

Previously Nav2 reported future extrapolation for map→odom, and goals were aborted with error_code=102. The local 5 Hz laser updates every 0.2 s, and SLAM by default publishes TF at the scan time plus 0.2 s, which leaves too little margin.

First restamp_tf=true was enabled while keeping the 0.2 s margin, and 6 navigation failures still occurred; in 189 diagnostic samples, the latest odom→base timestamp was ahead of map→odom by up to 1.474 s. This record only proves that there is a gap in time coverage; it alone cannot determine which scheduling or transport stage all of the delay comes from.

The final configuration is specific to this machine: restamp_tf=true, transform_timeout=2.0, transform_publish_period=0.02; use_sim_time=true on the key nodes. The original Nav2 parameters are kept, and exploration scoring, frontier filtering and controller plugins are unchanged. This setting keeps the latest map→odom estimate valid in time and does not predict future robot positions; accuracy and sensor health must be checked as well.

Official implementation references: [slam_toolbox 2.8.5](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp), [Nav2 MPPI path transformation](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_mppi_controller/src/path_handler.cpp).

The configuration is at ../../04_config/frontier_nav_tf.yaml, and before running it is confirmed through node services that it actually took effect. Both start_test_scene.sh and start_branch_wsl.sh use it; old scenes that are already running are not updated automatically. The order on Ctrl+C was also fixed so that navigation is cancelled/saved before ROS is shut down, avoiding duplicate-shutdown errors.

## Final retest

- Separate ROS domain 92, Gazebo partition ir_tf_margin2; the original domain-88 scene was not stopped or reconfigured.
- Test budget 600 s; it actually ended on its own after about 264.98 s without using up the budget.
- All 18 navigation goals succeeded; 0 failures, 0 cancellations, 0 overlapping active goals; the count of TF transformPose errors in the log is 0.
- Stop reason: frontiers_exhausted_under_filter. Rechecks on 3 different map callbacks all gave: 24 raw frontier cells, 0 safe frontier cells, 0 valid clusters.
- Odometry travelled 42.88 m; the separate Gazebo ground-truth trajectory is about 42.83 m.
- After the end, a single /odom reading showed all components of linear and angular velocity at 0.
- 262 matched pose samples: position RMSE 0.02729 m, maximum error 0.07962 m. 95th percentile of the observed-wall distance error 0.04537 m.
- In 262 TF diagnostic samples, the map→odom timestamp always covered the latest odom time; the smallest margin was about 0.434 s. This is a sampled diagnosis, not a formal proof for every controller query.

Compared with 4 TF failures within 3 minutes in the previous round, this round did not reproduce the fault; this is evidence from one scene retest and does not mean TF faults cannot occur under any load, map or machine. The 2 s parameter is a configuration for this machine and still needs to be unified and frozen before the formal experiments.

## Was the whole map explored

The scene wall geometry was rasterised offline at 0.05 m resolution, with the closed connected free region containing the spawn point as the denominator:

| Scope | Total area | Known coverage |
| --- | --- | --- |
| All indoor free area | 20.5425 m² | 99.81745% |
| Area reachable by the robot centre, at least 0.23 m from walls and connected to the spawn point | 13.8675 m² | 100% |

0.0375 m² (15 evaluation cells) of the whole indoor area remains unknown, located next to walls. The conclusion is "the reachable area is fully covered and the indoor geometric area is essentially complete", not "every map cell has been observed". No safe frontier does not equal strict 100% whole-map coverage.

The coverage evaluation uses ground truth with a fixed spawn alignment world_x=map_x-2, world_y=map_y, without fitting; ground truth does not enter navigation decisions. Map resolution, cell alignment and localization error affect the last few boundary cells. The known area of 21.405 m² includes occupied cells and cannot be used as the coverage denominator for indoor free area.

## Validation and records

All 10 frontier/coverage tests passed, and both launch scripts passed syntax checks. The logs and parameters of the first unsuccessful fix are kept; the previous round's results were not overwritten.

- [Events and trajectory of the final run](frontier_tf_margin2/run.json)
- [Final accuracy metrics](frontier_tf_margin2/evaluation.json)
- [Coverage and coordinates of residual areas](frontier_tf_margin2/final_coverage.json)
- [Coverage map](frontier_tf_margin2/final_coverage.png)
- [Trajectory versus map plot](frontier_tf_margin2/validation.png)
- [Actual parameters](frontier_tf_margin2/parameters.json)
- [Evidence of the first failed fix](frontier_tf_fixed/evaluation.json)

After testing, this round's isolated simulation was shut down. Suggested follow-up: retest from multiple start points/layouts before deciding whether to deal with the residual cells along walls; this round does not extend the algorithm further.
