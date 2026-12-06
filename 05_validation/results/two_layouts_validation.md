# Frontier validation on the two loop layouts

Date: 2026-11-14 (Europe/London). As the user requested, this round validates the existing shared frontier module on the other two maps, shows the exploration process in Gazebo / RViz, and updates this round's work log.

On both maps the reachable centre region reached 100% known, and all navigation goals succeeded; it still cannot be claimed that every indoor cell is known. The map with obstacles ended at the cap of 6 cleanups, with the residual unknown area mainly next to obstacles. The most obvious problem is that cleanup gains are small while back-and-forth trips across the map are long.

## Conditions and statistical measures

- Scenes: `underground_loop.sdf.xacro` and `underground_loop_obstacles.sdf.xacro`. The former has 21 walls and 2 devices; the latter adds 17 collision models, 40 in total, including barrier panels/posts, pipes and rubble.
- Both start online SLAM from world `(-4.5, 0)` with initial heading 0; no prebuilt map, scene ground truth or target IDs were fed to the explorer.
- Same exploration code, shared parameters and Nav2 configuration; 600 s wall-clock cap, 60 s cap per goal. After the runs, `shared_frontier_settings`, budget and goal limit were compared item by item and were identical. ROS domains 97/98 and the Gazebo partitions were used only to isolate the simulations.
- This round did not tune the exploration algorithm, and did not implement target detection, a separate mission state machine or the two strategies. The evaluator and the launch/display helper configuration are new in this round.
- Each map was run only once, without explicitly fixing the simulation random seed. This is a cross-layout pre-validation, not a formal statistical Baseline/Proposed comparison, and there are no paired same-map results from the old version, so it cannot be claimed that repeated routes dropped relative to the old version.
- Coverage uses a 0.05 m reference grid: floor area inside the enclosed environment connected to the spawn point, excluding all static colliders and the enclosed central island; "reachable centre" is further filtered by the 0.23 m traversal clearance. "Known" includes SLAM free and occupied cells; coverage does not equal classification accuracy and does not require the robot to have driven over every cell.
- map/world uses a fixed translation from the known spawn point, without post-hoc fitted registration. Poses are matched to Gazebo ground truth by nearest simulation time, with a maximum allowed difference of 0.3 s; the RMSE includes sampling-time matching error. The safety clearance is the centre distance from ground-truth sample points to static obstacles, not a proof of collision-free continuous body sweep.

Code and parameter snapshots, SHA256 and validation conditions are in [two_layouts_inputs](two_layouts_inputs/) and [protocol.json](two_layouts_inputs/protocol.json). Reproduction commands are in the [Frontier README](../../03_src/frontiers/README.md).

## Results

| Metric | Loop map | Loop map with obstacles |
|---|---:|---:|
| Reference indoor floor area | 68.860 m² | 66.915 m² |
| Reachable centre area | 55.530 m² | 49.9025 m² |
| Indoor known coverage | 99.9637% | 99.0996% |
| Reachable centre known coverage | 100% | 100% |
| Indoor residual unknown | 0.0250 m² | 0.6025 m² |
| Wall-clock time to the stop decision | 235.59 s | 368.89 s |
| Odometry travel | 43.13 m | 84.19 m |
| Navigation goals succeeded / sent | 13 / 13 | 18 / 18 |
| Ordinary / cleanup goals | 12 / 1 | 12 / 6 |
| Navigation failures / cancellations / overlapping active goals | 0 / 0 / 0 | 0 / 0 / 0 |
| Share of the route passing through cells again | 18.08% | 42.13% |
| Ordinary low-gain visits (<0.12 m²) | 2 | 0 |
| Ground-truth pose matched samples | 233 | 367 |
| Pose RMSE | 5.02 cm | 4.48 cm |
| Minimum centre-to-obstacle clearance in ground-truth samples | 27.91 cm | 27.79 cm |
| Share of ground-truth samples below 23 cm | 0% | 0% |
| Linear and angular velocity after the end | Both 0 | Both 0 |
| Stop reason | `frontiers_exhausted_after_cleanup` | `cleanup_attempt_limit` |

Repeated-route measure: the 1 Hz SLAM trajectory is interpolated, and it is the share of travel that re-enters a 0.25 m cell at least 5 s after the previous entry; this includes necessary return trips and is not the same as inefficiency. The two maps have different layouts, so 18.08% and 42.13% cannot be compared directly as before and after an algorithm improvement.

![Loop map coverage and trajectory](loop_validation/final_layout.png)

![Map with obstacles coverage and trajectory](obstacles_validation/final_layout.png)

Blue areas are known cells in the reference floor, orange is residual unknown, and grey is scene colliders; the blue line is the SLAM trajectory. The walls in the figures come from the offline reference geometry, not a map of SLAM wall accuracy.

## Cleanup cost and findings

| Change before/after cleanup within the same run | Loop map | Loop map with obstacles |
|---|---:|---:|
| Indoor coverage before cleanup | 99.9564% | 98.6102% |
| Indoor coverage after cleanup | 99.9637% | 99.0996% |
| Coverage gain | 0.0073 percentage points | 0.4894 percentage points |
| Reduction in unknown area | 0.0050 m² | 0.3275 m² |
| Extra travel | 12.03 m | 33.27 m |
| Extra time from cleanup start to stop | 45.32 s | 144.84 s |

On the loop map the robot drove about 12 m for a tiny information gain. On the map with obstacles, cleanup reduced the remaining unknown area by about 35.2% but added about 33 m, including two long back-and-forth trips. The current score only ranks the remaining candidates against each other, so even when the absolute information gain is very low, a long-distance cleanup may still be performed. This is the efficiency gap observed in this round; parameters were not changed ad hoc during validation.

On the loop map all residual unknown area is less than 1 cm from device boundaries; on the obstacle map about 94.6% of the residual unknown area is within 10 cm of obstacles, with a maximum of about 12.0 cm. Neither has unknown cells in the reachable centre region. Wall-adjacent differences are affected by rasterisation, fixed alignment and SLAM wall-line error; moving closer to obstacles or forcibly filling the map cannot be treated as a solution.

The assistant suggests that the next round study a "minimum expected gain / extra travel" threshold and a total cleanup travel budget, keeping them shared by both future strategies. Specific thresholds should be piloted first and then frozen; the user has not yet decided the development items after this round.

## Navigation and log anomalies

The actual parameter services of both runs confirmed `use_sim_time=true`, `restamp_tf=true`, `transform_timeout=2.0`, `transform_publish_period=0.02`. From the first `Begin navigating` to the end of the log excerpt there were no TF extrapolation error lines; during startup both had 7 messages waiting for TF, so the full startup log cannot be described as free of TF messages.

Although all navigation goals succeeded, the logs were not entirely free of anomalies: the loop map recorded 600 `worldToMap failed` lines and the obstacle map 3800, plus one `Failed to create a plan from potential`. They did not cause final goal failures; map growth and the planner's boundary handling deserve a separate investigation later, and this round does not assert a root cause from them. The raw logs and categorised statistics are kept. There were also RViz shader messages during startup, but in this round the map, navigation paths and Gazebo scene were actually observed to display normally.

## Checks and evidence

The original 26 checks plus 4 new layout geometry checks, 30 in total, passed. The new checks cover: exclusion of the enclosed central island, device occupancy in the actual map, counting all collision models, and the projected size of horizontal pipes. After residual-area statistics were added, the 4 layout checks passed again. Local Gazebo simulation is not written up as a physical robot test.

- Loop map: [raw run](loop_validation/run.json), [evaluation JSON](loop_validation/final_layout_evaluation.json), [pre-cleanup evaluation](loop_validation/pre_cleanup_layout_evaluation.json), [ground truth](loop_validation_truth.jsonl), [actual TF parameters](loop_validation/tf_parameters.json), [stop velocity](loop_validation/stopped_velocity.json), [navigation log](loop_validation/scene.log), [anomaly statistics](loop_validation/scene_diagnostics.json).
- Map with obstacles: [raw run](obstacles_validation/run.json), [evaluation JSON](obstacles_validation/final_layout_evaluation.json), [pre-cleanup evaluation](obstacles_validation/pre_cleanup_layout_evaluation.json), [ground truth](obstacles_validation_truth.jsonl), [actual TF parameters](obstacles_validation/tf_parameters.json), [stop velocity](obstacles_validation/stopped_velocity.json), [navigation log](obstacles_validation/scene.log), [anomaly statistics](obstacles_validation/scene_diagnostics.json).
- New: [general evaluator](../../03_src/frontiers/evaluate_layout.py), [geometry checks](../../03_src/frontiers/test_layout_evaluation.py), [layout launch script](../../03_src/frontiers/start_layout_test.sh), [RViz configuration](../../04_config/loop_validation.rviz).

This round has closed the first map and kept Gazebo / RViz for the second; the explorer has ended, the robot's velocity is zero, and ground-truth recording has stopped.
