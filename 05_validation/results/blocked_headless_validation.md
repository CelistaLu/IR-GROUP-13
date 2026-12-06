# Background frontier and SLAM validation in the half-sealed blocked scene

Date: 2026-11-18, Europe/London. The objects under test are the user's existing shared frontier module, the sequential Baseline test loop and the SLAM configuration; the mission state machine, target recognition and Proposed are not included.

## Conclusion

The blocked scene newly added on the A branch was downloaded, and two separate background tests starting from the spawn point were completed. The first run terminated early because of the safe-free-space check, with reachable coverage of only 41.30%; keeping that failure, a retest with the same code and parameters reached 100.00% reachable coverage, with stop reason `remaining_frontiers_unreachable_or_no_progress`. A single better result or the navigation goal success rate cannot be used to claim that exploration of the new scene passes reliably.

## Source and conditions

- Repository: [CelistaLu/IR-GROUP-13, features/A_simulation](https://github.com/CelistaLu/IR-GROUP-13/tree/features/A_simulation). Downloaded commit: `9ca4ac3482d88f1f495f071b6e038f19c37c24ac`.
- Separate download directory: `sheng_lin/A_simulation_20261118`; the old local adaptation in `sheng_lin/simulation` is kept.
- Scene: `members/sheng_lin/simulation/config/underground_blocked.sdf.xacro`; spawn world coordinates `(-4.5,0)`, yaw=0.
- 600 s wall-clock budget, 60 s per goal, 0.23 m traversal clearance, 0.35 m cleanup-point clearance; all existing frontier parameters unchanged.
- Online SLAM: `frontier_nav_tf.yaml`, restamp_tf=true, transform_timeout=2.0, MPPI transform_tolerance=0.5; verified through the parameter service during the run.
- `headless:=True`, `use_rviz:=False`; no Gazebo GUI or RViz was opened and no desktop operations were performed. ROS_DOMAIN_ID=108, with a separate GZ_PARTITION per run.
- To record ground truth offline, the SceneBroadcaster plugin was kept in a test-only copy of the world; the original repository disables it in headless mode. Collision/visual geometry was not changed, and the original scene was not modified. Ground truth is for evaluation only and is not read by the exploration node.
- Random seeds were not fixed, and the two runs do not form a formal paired experiment. The retest was added after the anomaly in the first run; the first run was not discarded, and the algorithm was not tuned for the new map.
- Before the simulations, all 41 existing frontier unit tests passed; SHA256 rechecks of source and parameters showed no change between the two runs.

## Map and coverage measure

The new scene is not an infinite map with an open outer boundary; the perimeter is still closed and the internal passages are partly blocked. The new blocked_ring seals off the lower loop, blocked_north_branch isolates the north valve, and partial_rubble leaves a narrow passage. Static collision geometry totals 49 model/collision records.

Reference areas use a 0.05 m grid: indoor floor connected to the spawn point 62.2025 m²; after filtering by the 0.23 m obstacle clearance, the area reachable by the robot centre is 44.9475 m². The enclosed central island, colliders and the isolated north area are not counted in the reachable denominator. The north VALVE at world `(0,5.1)` is unreachable by a geometric connectivity check; reachable coverage must not be judged insufficient because it was not explored, nor can the recognition task be claimed complete because of it.

Known coverage includes known free and occupied cells; the share of the reachable area classified as free is listed separately. Fixed spawn registration `world_x=map_x-4.5, world_y=map_y`, without fitting to correct offsets; ground-truth poses are matched by simulation time with a maximum time difference of 0.3 s. The occupied-cell surface error is a one-way observed error and does not represent accuracy in unscanned areas; the safety metric is discrete centre sampling, not a continuous body collision proof.

## Measured results

| Metric | First run | Retest |
| --- | ---: | ---: |
| Known coverage of the reachable centre region | 41.3037% | 100.0000% |
| Share of the reachable centre region marked free | 41.3037% | 100.0000% |
| Coverage of the indoor area connected to the spawn point (including along walls) | 41.1197% | 98.6697% |
| Residual unknown area in the reachable region | 26.3825 m² | 0.0000 m² |
| Indoor residual unknown area | 36.6250 m² | 0.8275 m² |
| Time of the last pose sample (approximate run duration) | 82.17 s | 349.69 s |
| Total odometry travel | 13.22 m | 58.29 m |
| Navigations succeeded / sent | 5 / 6 | 15 / 15 |
| Navigation failures / cancellations / overlapping active goals | 1 / 0 / 0 | 0 / 0 / 0 |
| Cleanup travel | 3.05 m | 12.23 m |
| Share of repeated segments (including necessary return trips) | 17.69% | 35.62% |
| Localization RMSE | 3.66 cm | 3.31 cm |
| Ground-truth pose matched samples | 79 | 345 |
| P95 distance from observed occupied cells to collision surfaces | 5.26 cm | 7.50 cm |
| Minimum centre-to-obstacle clearance in ground-truth samples | 29.55 cm | 29.54 cm |
| Share of ground-truth samples below 23 cm | 0.00% | 0.00% |
| TF transform anomaly log lines during navigation | 2 | 0 |
| worldToMap error log lines | 0 | 0 |
| Controller Failed to make progress log lines | 0 | 4 |
| Velocity samples after stopping | 137 | 140 |
| Maximum absolute linear / angular velocity after stopping | 0.0 / 0.0 | 0.0 / 0.0 |
| Stop reason | `robot_not_in_safe_free_space` | `remaining_frontiers_unreachable_or_no_progress` |

Note on the time measure: `elapsed_stop_s` in the old `evaluate_layout.py` actually takes the time of the last event, not the strict program exit time. The retest's last visit event was at 313.665 s, after which about 35 s of no-candidate rechecks were still performed; this table uses the last pose sample time of about 349.69 s as the run duration, and 313.665 s must not be reported as the end time.

When the retest stopped, there was still a small cluster of 3 safe boundary cells, but it had no usable approach point, so the run finally ended at the no-candidate/no-progress limit. Independent evaluation shows that the shares of the reference reachable region that are known and classified as free are both 100%; the remaining 0.8275 m² of unknown area lies along the walls, at most about 0.178 m from reference obstacles. This result does not mean that every cell is known or that the sign recognition task is complete. The retest log also has 4 controller no-progress errors, and all goals eventually succeeded, so 15/15 cannot be written up as a run entirely free of anomalies.

## Diagnosis of the early termination

The first run stopped with `robot_not_in_safe_free_space`, not normal frontier exhaustion. The last logged pose is about map `(3.868,-2.689)`, world `(-0.632,-2.689)`; replaying the final map, the cell value there is 0 (free), but the online obstacle clearance is about 0.22361 m, below 0.23 m. The nearest safe cell meeting the clearance is about 0.035 m from the last pose. When the connected start cell does not meet the safety condition, the code exits directly without waiting for re-observation or invoking recovery. This explains why the run could stop early even after reaching a goal.

The replay above uses the last sampled pose and the final map, not a strictly synchronised snapshot of the termination decision; it is therefore supporting diagnosis, and not all of the difference is attributed to a single cause. The minimum centre clearance in the first run's separate ground-truth samples was about 0.29554 m, showing a difference between the online grid clearance and the real geometric clearance. Do not remove the warning by lowering the safety threshold or forcibly filling unknown cells as free.

The first run also had one navigation failure with error=102, corresponding to two log lines of controller TF extrapolation anomalies, after which exploration continued. The existing TF configuration still cannot guarantee zero anomalies in this new scene.

## Suggested follow-up

Prioritise a bounded re-observation/recovery flow for when the robot's current cell does not meet the safety condition, and record the synchronised map, pose and clearance at the triggering moment; keep the 0.23 m traversal constraint. Also investigate this run's TF delay, then validate the new scene with repeated runs under fixed conditions. These are suggestions; this round did not modify the frontier algorithm, state machine or navigation thresholds.

## Reproduction and evidence

Before reproducing, prepare the following directory structure in Ubuntu. Check out this C branch as `C_Exploration_Mission`; check out the A branch at the commit given in this report as the sibling `sheng_lin/A_simulation_20261118`. Running requires an existing ROS 2 Jazzy, Nav2, Gazebo, slam_toolbox and Python NumPy/SciPy/Matplotlib; the PGM map saved by A is not loaded as exploration input.

```text
workspace/
  C_Exploration_Mission/       this C branch
  sheng_lin/A_simulation_20261118/   A branch, commit 9ca4ac3482d88f1f495f071b6e038f19c37c24ac
```

Run in an Ubuntu terminal in that workspace directory (use a new output directory name each time):

```bash
source /opt/ros/jazzy/setup.bash
python3 C_Exploration_Mission/06_experiments/run_blocked_headless.py blocked_new_run
```

The test runner, supplementary analyser and report generator are saved as `06_experiments/run_blocked_headless.py`, `analyze_blocked_run.py` and `write_blocked_report.py` respectively. The exact source and configuration snapshots of the historical runs are in each run's `inputs/`; the SHA256 values correspond to the original bytes at the time, and converting source line endings also changes the hashes.

The runner automatically launches the background scene, verifies parameters, records ground truth, runs exploration, measures the stop velocity, stops this run's processes and evaluates. It refuses to overwrite an existing output directory.

### Evidence from run 1

- [Conditions and source hashes](blocked_20261118_run1/inputs/protocol.json), [reference geometry](blocked_20261118_run1/inputs/reference_geometry.json), [run parameters](blocked_20261118_run1/tf_parameters.json).
- [Run data](blocked_20261118_run1/exploration/run.json), [coverage and localization metrics](blocked_20261118_run1/exploration/final_layout_evaluation.json), [supplementary diagnostics](blocked_20261118_run1/diagnostics.json).
- [Scene log](blocked_20261118_run1/scene.log), [exploration log](blocked_20261118_run1/explorer.log), [ground-truth record](blocked_20261118_run1/truth.jsonl), [stop velocity](blocked_20261118_run1/stopped_velocity.json), [process and hash recheck](blocked_20261118_run1/process_status.json).

![Run 1 coverage and trajectory](blocked_20261118_run1/exploration/final_layout.png)

### Evidence from run 2

- [Conditions and source hashes](blocked_20261118_run2/inputs/protocol.json), [reference geometry](blocked_20261118_run2/inputs/reference_geometry.json), [run parameters](blocked_20261118_run2/tf_parameters.json).
- [Run data](blocked_20261118_run2/exploration/run.json), [coverage and localization metrics](blocked_20261118_run2/exploration/final_layout_evaluation.json), [supplementary diagnostics](blocked_20261118_run2/diagnostics.json).
- [Scene log](blocked_20261118_run2/scene.log), [exploration log](blocked_20261118_run2/explorer.log), [ground-truth record](blocked_20261118_run2/truth.jsonl), [stop velocity](blocked_20261118_run2/stopped_velocity.json), [process and hash recheck](blocked_20261118_run2/process_status.json).

![Run 2 coverage and trajectory](blocked_20261118_run2/exploration/final_layout.png)

## Note on GitHub archiving

On 2026-11-24 the data of these two runs were archived to the C branch. Both the failed first run and the retest are kept in full. This archiving did not rerun the simulation or change any test values, and did not update the work progress log.

Following the C branch's log publishing convention, only the local user directory prefixes in logs and JSON were replaced with `/home/user` or `/workspace/IR_project`; metrics, trajectories, timestamps, the meaning of error messages and the frozen source were not changed. The specific files and their hashes before and after publishing are in the [publishing manifest](blocked_upload_manifest.json). The raw unreplaced data are still kept locally.

The KeyboardInterrupt in `truth_recorder.log` is the exit record produced by stopping the recorder at the end of the test; the ground-truth samples were saved and used for offline evaluation. All test processes of both runs have been stopped.
