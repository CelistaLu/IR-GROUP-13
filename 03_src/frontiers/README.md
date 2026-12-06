# Frontier Exploration and Baseline Test Entry Point

This directory implements online frontier extraction and a sequential navigation test loop. The standalone mission state machine, the Proposed strategy, and target detection/registration integration are not implemented yet. Here, Baseline is only the behaviour rule of the test loop: it does not switch goals until the current goal is reached, fails, or times out.

## Files
- frontier_core.py: grid classification, wall clearance, frontier clustering, connectivity filtering, candidate scoring.
- frontier_selector.py: candidate scoring and visit-memory interface shared by both strategies; contains no goal-switching logic.
- frontier_cleanup.py: bounded cleanup-sweep point selection after ordinary frontiers are exhausted; keeps the travel clearance and observes wall-adjacent unknown cells from open space further away.
- baseline_explorer.py: subscribes to the online map/laser/odometry and TF, calls Nav2 path checking and navigation, and writes logs and map snapshots.
- test_frontier_core.py: standalone algorithm tests.
- start_test_scene.sh: starts the A-branch simulation isolated from the original scene.
- record_truth.py, evaluate_run.py: used for independent evaluation only; the explorer never reads scene ground truth.

## Algorithm
Free cells have values 0–20, unknown is -1, obstacles are >=65, and all other non-free values are not traversable. A free cell 4-adjacent to an unknown cell is a raw frontier. Boundaries closer than 0.23 m to a wall are filtered out; the rest are clustered with 8-adjacency, keeping groups of at least 3 cells.

Approach points are chosen in the safe free region connected to the robot, about 0.35 m from the boundary. Points closer than 0.65 m to the robot are excluded first; then each boundary group gets up to 12 approach points spaced about 0.65 m apart, so that the whole group is not filtered out after choosing a single near point.

The shared selector casts 72 rays to estimate the unknown area within 1.5 m of a candidate; rays stop at known obstacles. This range is a scoring window, not the maximum laser range. The minimum estimated area is 0.12 m², and the score is `estimated unknown area / (1 + 0.5 × known-free-space path length) / (1 + 3 × non-expired nearby visit count)`. It is an approximate information value and does not guarantee the actual scan gain. The boundary-length score kept in the core functions is only a compatibility field for candidate generation; the runtime entry point ultimately uses the shared selector's score. Before every goal is sent, Nav2 ComputePathToPose re-validates the path.

Visit records use map coordinates; array indices, which change as the SLAM map grows, cannot be used as identity. Visits within 0.65 m lower a candidate's priority; after two consecutive low-gain visits (local newly known area below 0.12 m²), nearby goals are temporarily no longer selected. Visit history is not cleared after 30 seconds; an old penalty is lifted only when at least 0.20 m² of new evidence appears nearby. This rule only restricts goal selection and still allows the robot to travel along an already visited corridor to other branches. When no valid new map is received, the gain is recorded as null, not as zero gain. Failures and path rejections have their own bounded cooldown.

After a goal result returns, the explorer waits up to 6 seconds for a new map, then records local map growth and re-extracts frontiers. The area within 0.65 m of recent goals is temporarily excluded for 30 seconds. The default per-goal limit is 45 seconds and the default total test budget is 180 seconds, both in wall-clock time. On timeout it first requests cancellation and only continues or ends after the cancellation is acknowledged.

When ordinary frontiers are exhausted, it first tries the safe cleanup sweep described below; if no cleanup point is available or the cleanup limit is reached, it rechecks over 3 different map callbacks before ending. If ordinary frontiers remain but no usable candidate exists for more than 35 seconds, it ends as unreachable/no progress. Startup not ready, stale inputs, and unacknowledged cancellation each record their own failure reason. These are only test safeguards, not a complete mission state machine or a production recovery strategy.

## Running on Ubuntu / WSL
Requires an existing ROS 2 Jazzy, Nav2, SLAM and Gazebo setup, plus numpy/scipy for the system Python. Plotting evaluation additionally needs matplotlib; this machine already has it.

Open both terminals at the submission repository root. In terminal 1, start the scene.
```bash
bash 03_src/frontiers/start_test_scene.sh
```
Defaults are ROS_DOMAIN_ID=89 and GZ_PARTITION=ir_frontier_test, isolated from the original scene's domain 88. Other domains and partitions can be set before launch; all ROS commands below must use the same domain. Wait for Navigation active before testing.

Terminal 2:
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=89
python3 03_src/frontiers/baseline_explorer.py --output 05_validation/results/my_frontier_test --budget 180
```
Use a different output directory each time; the program refuses to overwrite existing results. Do not send manual goals from RViz while the robot is moving. The output topic /frontier_candidates is a MarkerArray and can be added as a display in RViz.

Algorithm tests:
```bash
python3 -m unittest discover -s 03_src/frontiers -p 'test_*.py' -v
```

Stopping the simulation: first wait for exploration to exit and confirm the robot has stopped, then press Ctrl+C in Terminal 1. Do not confuse the RViz windows of the original domain 88 and the test domain.

## Results and Limitations
Each run outputs run.json, initial/final map.npy, map.json and PGM. run.json contains goal-sent and result events, cancellation acknowledgements, map area, trajectory, distance travelled and stop reason. Known area includes both free and occupied cells and is not the same as true environment coverage.

Accuracy evaluation reads Gazebo ground truth and scene walls separately. The test uses the known spawn pose for a fixed alignment: world_x=map_x-2, world_y=map_y; this is not a general world/map TF interface. Trajectories are matched by simulation time with a maximum time difference of 0.3 seconds. Wall error only evaluates how well observed occupied cells fit the wall surfaces; it cannot prove the accuracy of unobserved regions or of the whole map. A's scene odometry is currently used; this does not mean B's custom odometry has been validated.

Full results and known issues for this round are in the [frontier validation report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/frontier_validation.md). Logs keep failures; reaching the end of the time budget cannot be counted as a fully successful exploration.

## Longer validation after the TF fix

The launch script now uses 04_config/frontier_nav_tf.yaml, which sets SLAM restamp_tf=true and transform_timeout=2.0; the original Nav2 parameters are kept. An already running old scene must be restarted to load it. Detailed reasons and limitations are in the [TF configuration notes](../../04_config/TF_FIX_NOTES.md).

Add --budget 600 --goal-timeout 60 to the run command to use a 10-minute wall-clock limit to check whether frontiers are exhausted naturally. The time budget is not the same as exploration completion; always check the stop reason and the independent coverage.

Results after the TF fix are in the [TF validation report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/tf_fix_validation.md). evaluate_coverage.py is only for offline evaluation of in-scene coverage and does not provide goals to the robot.

## Shared interface for the two future strategies

Each run creates its own `FrontierSelector()`; memory must not be kept across experiments. `select(grid, resolution, origin, robot_xy, now)` returns ranked candidates and filter reasons; `begin` saves pre-visit local evidence, `finish` receives the post-visit map and result, and `defer` handles the short cooldown after a path rejection. `FrontierSettings` defines the shared thresholds in one place, and run logs save the actual values. Inputs must not include scene ground truth or ground-truth target coordinates.

Currently only the sequential test loop uses this interface. In future, both strategies must share these settings, gain definitions and update rules; the difference lies in "when to re-evaluate / whether to switch mid-way", not in extra Proposed-only optimisations added to frontier scoring. A mid-way switch that did not reach its goal cannot be marked as a successful visit. Shared parameters are frozen through a pilot experiment before the formal experiments.

`evaluate_efficiency.py` computes offline the length of route re-passing over 0.25 m cells, repeated visits to nearby goals, and low-gain visits. Repeated segments include necessary return trips and are not equivalent to wasted routes. This change and its validation are described in the [shared frontier optimisation report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/shared_frontier_validation.md).

## Safe cleanup observation

A cleanup sweep runs when the number of ordinary frontier clusters is zero; it is also allowed, after finishing a navigation goal, to observe small gaps along known walls on the way. Unknown cells directly adjacent to online free cells are the observation targets; the robot never uses these wall-adjacent cells as navigation goals. A candidate must lie in known free space, be connected to the robot with the original 0.23 m travel clearance, and itself be at least 0.35 m from known obstacles. Nav2 still has to validate the path.

Line of sight is checked within 1.5 m of the goal; supercover grid rays require every cell before the endpoint to be known free, forbidding seeing through walls or peeking between two diagonally adjacent obstacles. Candidates are ranked by visible unknown area / (1 + known path length), without using scene ground truth. At most 6 cleanup points are tried, at most once per 0.8 m neighbourhood; cleanup stops after two consecutive failures, a missing valid new map, or local growth below 0.01 m². Local evidence uses a 0.05 m probe; ordinary exploration still uses a 0.1 m probe.

After the efficiency optimisation, candidates that pass the cost check are tiered so that those within 3 m along the known safe path come first, and within a tier they are still scored by the gain/distance above. When normal exploration is about to head for a candidate at least 4 m away, it may first do one on-the-way cleanup: it only observes unknown edges within 0.23 m of known obstacles, the cleanup point is within 3 m of travel, and the estimated extra distance of `robot → cleanup point → original next goal` relative to the direct path, computed on the current online map, is at most 1 m. Known safe grid path lengths are used; straight-line distances through walls cannot be substituted. This limit is an estimate made at selection time; the post-visit map and the next goal may change, so it does not promise that the actual total extra distance will be at most 1 m.

On-the-way cleanup happens at most 2 times and counts towards the original total limit of 6, keeping the remaining attempts for the final stage; there is no switching mid-way through an active navigation goal. When normal exploration gains at least 0.20 m² of new local evidence, the consecutive no-progress cleanup counter can be cleared, but the total count and the tried neighbourhoods are not cleared. In the logs, `opportunistic=true` marks on-the-way cleanup; `pre_cleanup` is the snapshot before the first cleanup of any kind, and `pre_terminal_cleanup` is the snapshot before the first cleanup after ordinary frontiers are exhausted; the two must not be mixed up. The actual distance of all cleanups is counted, not just the final-stage distance.

The first efficiency optimisation reproduced a long return trip on the loop map; three full results (including the worse runs) are in the [cleanup efficiency report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/cleanup_efficiency_validation.md). The user then explicitly set the acceptance criterion as "reachable area stays at 100%, and wall-adjacent coverage differences are reported truthfully". The current version adds the cost limits below; evidence from multiple validations must still be kept before the formal experiments.

- The cost threshold is applied only to cleanup near known obstacles: skip when the expected gain is below 0.12 m² and the known path exceeds 4 m; wall-adjacent cleanup additionally shares a 10 m travel budget, which includes on-the-way cleanup.
- `protects_open_unknown=true` means that among the unknown cells visible from the candidate, some are at least 0.23 m from online known obstacles. Such candidates, which may add open-area coverage, and all regular frontiers are not subject to the cost limits above. This flag is a conservative online estimate, not a claim, based on ground truth, that the region is definitely reachable.
- It checks the safe grid path first and then rechecks with the full path length returned by Nav2; after the visit, `finish(..., travel_m=actual odometry increment)` counts it against the budget, including distance already travelled by failed navigations. Both future strategies must pass the actual travel in the same way. Replanning during a single execution may make the actual distance exceed the estimate, so the budget is a limit applied before a goal is sent, not a hard cap enforcing an emergency stop at runtime.
- Logs record the number of cost-filtered candidates, the wall-adjacent cleanup distance used, protected candidates, and `cleanup_cost_rejected`. The stop reason `cleanup_cost_limit` only says that the remaining candidates were constrained by cost; it does not mean coverage met the target. Reachable area and indoor coverage must still be reported offline.

In the current cost-limited version, the retests on both maps met the user-confirmed 100% reachable-area standard; wall-adjacent differences and historical worse runs are kept. See the [cost-limited version validation report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/bounded_cleanup_validation.md). These two simulations do not replace the repeated, fixed-condition validation of the formal experiments.

In the run logs, `kind=cleanup` marks a cleanup, and `pre_cleanup_map.*` is saved before the first cleanup. Exit reasons distinguish candidate exhaustion, count limit and no-progress limit; an exit reason cannot be used to claim 100% coverage of the real map. Wall-adjacent unknown cells may lie behind the SLAM wall line, and geometric reference coverage is affected by registration and rasterisation; the metric must not be improved by lowering the safety distance, selecting points with ground truth, or forcing unknown cells to free. Cleanup may add necessary return trips, so coverage gain and extra distance should be reported together. See the [cleanup coverage validation](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/cleanup_validation.md).

## Validation on the other two maps

Run the commands below from the project root; `loop` is the loop map and `obstacles` is the loop map with obstacles. The script uses the same `frontier_nav_tf.yaml`, spawns at world `(-4.5, 0)` in both cases, and opens Gazebo and RViz. Run only one map at a time; run the two commands below in separate terminals with the same ROS domain.

```bash
export ROS_DOMAIN_ID=98 GZ_PARTITION=ir_obstacles_validation
bash 03_src/frontiers/start_layout_test.sh obstacles
```

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=98
python3 03_src/frontiers/baseline_explorer.py \
  --output 05_validation/results/my_obstacles_run \
  --budget 600 --goal-timeout 60
```

Independent ground-truth recording must start before exploration and use the same `GZ_PARTITION` as the scene:

```bash
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=ir_obstacles_validation
python3 03_src/frontiers/record_truth.py \
  05_validation/results/my_obstacles_truth.jsonl 680
```

Afterwards, use the new generic loop-layout evaluator:

```bash
python3 03_src/frontiers/evaluate_layout.py \
  05_validation/results/my_obstacles_run \
  06_experiments/mission_integration_20261124/members/sheng_lin/simulation/config/underground_loop_obstacles.sdf.xacro \
  --truth 05_validation/results/my_obstacles_truth.jsonl
```

This evaluator includes all static collision objects and excludes the enclosed central island; horizontal pipes use their ground projection. The default fixed alignment is `world_x=map_x-4.5, world_y=map_y`; the `-2` offset of the first map must not be reused. The command lines of the old `evaluate_coverage.py` / `evaluate_run.py` / `evaluate_clearance.py` are still specific to the first branch map and are not used for the loop maps. This round only validates the existing shared algorithm; exploration thresholds were not tuned for the new maps. Results and limitations are in the [two-layout validation report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/two_layouts_validation.md).
## Headless-only test of the new blocked layout

On 2026-11-18 the underground_blocked scene was downloaded from the A branch, and two independent headless tests were completed with the existing algorithm and parameters. In the first round a safety check exited early; the retest reached 100% reachable coverage. Failures, navigation recoveries and coverage differences are all kept; see the [headless test report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/blocked_headless_validation.md).
The [test runner used for those trials](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/06_experiments/run_blocked_headless.py) is available in the historical C snapshot. It disables the Gazebo GUI and RViz, uses ground truth only for offline evaluation, and stops this round's processes automatically at the end. The original algorithm code and parameters were not modified.
