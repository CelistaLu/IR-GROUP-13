# Branch map: SLAM parameters versus navigation TF failures

Date: 2026-11-26 (Europe/London). This experiment is a descriptive pilot under the same B wheel odometry chain; each group has 3 formal runs plus 1 diagnostic run each. Random seeds are not controlled, and no statistical significance test is performed.

## 1. Experimental conditions, versions and rebuild check

Only `g13_mission` was rebuilt, through `scripts/rebuild.sh`. The 36 installed source/data files match the source files one by one by SHA256, with no extra installed Python files. The four test groups gave **60 + 41 + 16 + 42 = 159 passed, 0 failed, 0 skipped**, and the simulation was started only after all passed. See the [build log](build.log), [per-file install check](installed_files.json) and [test results](unit_suites.json).

B uses the existing 11-24 workspace `f688e69248e4e1028f13c06395b59ae8b329467d`; the simulation uses A's `members/sheng_lin/simulation` assets inside that snapshot. The A vision copy version is `6306b80a61f9e86d7f803a6d7b9be2dfcb774863`; there was no detection this time and the vision nodes were not started. C is the local 11-26 source "create instances only after confirmation", with per-file hashes in [provenance.json](provenance.json); no commit was created.

Fixed conditions: branch, Baseline, trust_id, the original `config/mission.yaml` defaults, B wheel odometry, headless. Each run had its own ROS domain, alternating default/restamp; both conditions pass `--slam-params-file` explicitly. The original run script only gained `--log-root`, with the default directory unchanged; see the [script diff](run_live_test.diff). The diagnostic subscriber was started only in the extra diagnostic runs.

| Condition | File | restamp_tf | transform_timeout | SHA256 |
| --- | --- | --- | --- | --- |
| default | [Verbatim copy](inputs/slam_b_default.yaml) | Not declared in file; read back false | 0.2 | 82a98a92d71f0b91265bfcef85ce75e9384e2bda36c9005257d8f49fc3908027 |
| restamp | [Two overrides](inputs/slam_restamp.yaml) | true | 2.0 | 53a662cf41d05df9b22d42d92d7c8ea1f54333f0fd77a31f79101f1dee70ab5c |

The full difference between the two files is below; a semantic YAML comparison confirmed that only these two items differ. map_update_interval=1.0, minimum_time_interval=0.1, transform_publish_period=0.02 and others are unchanged.

```diff
--- inputs/slam_b_default.yaml
+++ inputs/slam_restamp.yaml
@@ -15,7 +15,8 @@
     minimum_travel_heading: 0.05
     transform_publish_period: 0.02
     map_update_interval: 1.0
-    transform_timeout: 0.2
+    restamp_tf: true
+    transform_timeout: 2.0
     tf_buffer_duration: 30.0
     throttle_scans: 1
     do_loop_closing: true
```

| Order | Run | Purpose | Actual restamp_tf | Actual timeout | Parameters valid |
| --- | --- | --- | --- | --- | --- |
| 1 | [tf_default_01](tf_default_01/experiment_check.json) | Formal | false | 0.2 | Yes |
| 2 | [tf_restamp_01](tf_restamp_01/experiment_check.json) | Formal | true | 2.0 | Yes |
| 3 | [tf_default_02](tf_default_02/experiment_check.json) | Formal | false | 0.2 | Yes |
| 4 | [tf_restamp_02](tf_restamp_02/experiment_check.json) | Formal | true | 2.0 | Yes |
| 5 | [tf_default_03](tf_default_03/experiment_check.json) | Formal | false | 0.2 | Yes |
| 6 | [tf_restamp_03](tf_restamp_03/experiment_check.json) | Formal | true | 2.0 | Yes |
| 7 | [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | Diagnostic, not in summary | false | 0.2 | Yes |
| 8 | [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | Diagnostic, not in summary | true | 2.0 | Yes |

Each run's raw parameter read-back file is `selected_actual_params.json` in the corresponding log directory. The SLAM hash in C's `run_context.json` was checked against B's recorder metadata run by run; commands and order are in [run_order.jsonl](run_order.jsonl).

B's metadata hashes of the world, navigation parameters, localization parameters and manifest are consistent across runs. The raw hash of the generated robot SDF includes each run's temporary file path and therefore differs; the [offline replay check](robot_hash_replay/result.json) and [diff](robot_hash_replay/generated_robot.diff) verify that the same input expanded in different directories changes only xacro comments, and the XML without comments is identical. No A/B source files were changed.

## 2. Per-run results and formal run summary

All times are simulated seconds from mission start to result saving; distance is B's cumulative wheel odometry. Successes/aborts/active cancellations are counted by NavigateToPose terminal state; rotation sweeps are not counted as navigation goals. `102` is a subset of aborts; active cancellations are not mixed into the error abort rate.

| Run | End reason | Standstill verified | Time s | Distance m | Sent | Succeeded | Aborted (error codes) | Actively cancelled | Recoveries |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | exploration_exhausted_incomplete | Yes | 125.400 | 17.241 | 6 | 5 | 0 (none) | 1 | 2 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | exploration_exhausted_incomplete | Yes | 112.800 | 15.604 | 6 | 4 | 2 ({'102': 2}) | 0 | 0 |
| [tf_default_02](tf_default_02/experiment_check.json) | recovery_limit | Yes | 112.200 | 15.358 | 8 | 4 | 4 ({'102': 4}) | 0 | 4 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | recovery_limit | Yes | 120.798 | 6.653 | 4 | 3 | 1 ({'102': 1}) | 0 | 4 |
| [tf_default_03](tf_default_03/experiment_check.json) | exploration_exhausted_incomplete | Yes | 121.800 | 14.024 | 6 | 4 | 2 ({'102': 2}) | 0 | 3 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | exploration_exhausted_incomplete | Yes | 110.400 | 14.365 | 7 | 4 | 3 ({'102': 3}) | 0 | 0 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | exploration_exhausted_incomplete | Yes | 121.200 | 15.302 | 7 | 5 | 2 ({'102': 2}) | 0 | 2 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | exploration_exhausted_incomplete | Yes | 200.400 | 19.898 | 7 | 7 | 0 (none) | 0 | 0 |

`exploration_exhausted_incomplete` is the expected termination of exploration without detection; `recovery_limit` is an actual mission failure and is still included as a valid experimental result. C's raw output is kept in `C_Exploration_Mission/results/<run_id>/`.

| Run | Indoor known cells % | Reachable centre % | future log lines | past log lines | data too old lines |
| --- | --- | --- | --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | 99.915 | 100.000 | 0 | 0 | 1 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | 99.659 | 100.000 | 2 | 4 | 0 |
| [tf_default_02](tf_default_02/experiment_check.json) | 99.051 | 100.000 | 4 | 0 | 0 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | 94.280 | 98.143 | 1 | 4 | 0 |
| [tf_default_03](tf_default_03/experiment_check.json) | 99.440 | 100.000 | 2 | 0 | 0 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | 99.598 | 100.000 | 3 | 4 | 0 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | 99.866 | 100.000 | 2 | 0 | 0 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | 99.769 | 100.000 | 0 | 3 | 0 |

Coverage reuses `03_src/frontiers/evaluate_coverage.py`, exactly as for 11-24's `c_branch_b_default_06`: 0.05 m reference grid, reachable centre at least 0.23 m from walls, fixed spawn-point coordinate alignment; wall geometry is read only after the run ends. Each run's `final_coverage.json/png` and `coverage_evaluation.log` are saved.

**Median [minimum, maximum]** of the formal runs (n=3 per group; diagnostic runs excluded):

| Metric | default | restamp |
| --- | --- | --- |
| Simulated time s | 121.800 [112.200, 125.400] | 112.800 [110.400, 120.798] |
| Distance m | 15.358 [14.024, 17.241] | 14.365 [6.653, 15.604] |
| Goals sent | 6.000 [6.000, 8.000] | 6.000 [4.000, 7.000] |
| Goals succeeded | 4.000 [4.000, 5.000] | 4.000 [3.000, 4.000] |
| Goals aborted | 2.000 [0.000, 4.000] | 2.000 [1.000, 3.000] |
| 102 aborts | 2.000 [0.000, 4.000] | 2.000 [1.000, 3.000] |
| Active cancellations | 0.000 [0.000, 1.000] | 0.000 [0.000, 0.000] |
| future log lines | 2.000 [0.000, 4.000] | 2.000 [1.000, 3.000] |
| past log lines | 0.000 [0.000, 0.000] | 4.000 [4.000, 4.000] |
| data too old lines | 0.000 [0.000, 1.000] | 0.000 [0.000, 0.000] |
| Indoor known cells % | 99.440 [99.051, 99.915] | 99.598 [94.280, 99.659] |
| Reachable centre % | 100.000 [100.000, 100.000] | 100.000 [98.143, 100.000] |
| B total pose rows | 3470.000 [3206.000, 3584.000] | 3291.000 [3225.000, 3516.000] |
| B total invalid map pose rows | 172.000 [160.000, 230.000] | 70.000 [65.000, 70.000] |
| Invalid map pose rate in mission window % | 4.848 [4.421, 7.125] | 0.328 [0.192, 0.359] |
| Recoveries | 3.000 [2.000, 4.000] | 0.000 [0.000, 4.000] |

| Condition | Formal runs | Sent/succeeded/aborted/actively cancelled | 102 / terminal goals not actively cancelled |
| --- | --- | --- | --- |
| default | 3 | 20/13/6/1 | 6/19 |
| restamp | 3 | 17/11/6/0 | 6/17 |

Goals within one run are not independent samples, and routes also change because of failures/recoveries; the summarised goal ratios only describe these runs and are not used as a statistical test.

## 3. TF logs: counts by node and direction, and per-occurrence time differences

The counts below are raw log lines; follow-up messages such as "unable to transform goal pose" are not counted again as a 102 abort. Startup waits may also print `tf error` at INFO level; these are kept and marked with their phase in the details, so the past total does not equal the number of navigation failures during the mission.

| Node:type | default formal total | restamp formal total | default diagnostic | restamp diagnostic |
| --- | --- | --- | --- | --- |
| controller_server:age_detail | 1 | 0 | 0 | 0 |
| controller_server:data_too_old | 1 | 0 | 0 | 0 |
| controller_server:frame_missing | 13 | 4 | 2 | 3 |
| controller_server:future | 6 | 6 | 2 | 0 |
| controller_server:goal_transform_failed | 6 | 6 | 2 | 0 |
| controller_server:other_tf | 1 | 0 | 0 | 0 |
| planner_server:past | 0 | 12 | 0 | 3 |

| Run:line | Node | Direction/level | Phase | Request time s | Latest/earliest TF s | Time difference ms | Queried frames |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_01:367](tf_default_01/launch.log) | controller_server | age_detail/ERROR | During mission | 47.802000 | 45.800000 | 2002.000 | See adjacent raw log lines |
| [tf_restamp_01:260](tf_restamp_01/launch.log) | planner_server | past/INFO | Before start | 0.504000 | 2.219000 | 1715.000 | base_link → map |
| [tf_restamp_01:262](tf_restamp_01/launch.log) | planner_server | past/INFO | Before start | 1.008000 | 2.219000 | 1211.000 | base_link → map |
| [tf_restamp_01:263](tf_restamp_01/launch.log) | planner_server | past/INFO | Before start | 1.512000 | 2.219000 | 707.000 | base_link → map |
| [tf_restamp_01:264](tf_restamp_01/launch.log) | planner_server | past/INFO | Before start | 2.016000 | 2.219000 | 203.000 | base_link → map |
| [tf_restamp_01:339](tf_restamp_01/launch.log) | controller_server | future/ERROR | During mission | 27.180000 | 27.158000 | 22.000 | map → odom |
| [tf_restamp_01:377](tf_restamp_01/launch.log) | controller_server | future/ERROR | During mission | 59.436000 | 59.414000 | 22.000 | map → odom |
| [tf_default_02:322](tf_default_02/launch.log) | controller_server | future/ERROR | During mission | 16.236000 | 16.202000 | 34.000 | map → odom |
| [tf_default_02:360](tf_default_02/launch.log) | controller_server | future/ERROR | During mission | 48.420000 | 48.401000 | 19.000 | map → odom |
| [tf_default_02:403](tf_default_02/launch.log) | controller_server | future/ERROR | During mission | 80.856000 | 80.801000 | 55.000 | map → odom |
| [tf_default_02:440](tf_default_02/launch.log) | controller_server | future/ERROR | During mission | 113.004000 | 113.000000 | 4.000 | map → odom |
| [tf_restamp_02:260](tf_restamp_02/launch.log) | planner_server | past/INFO | Before start | 0.540000 | 2.222000 | 1682.000 | base_link → map |
| [tf_restamp_02:261](tf_restamp_02/launch.log) | planner_server | past/INFO | Before start | 1.044000 | 2.222000 | 1178.000 | base_link → map |
| [tf_restamp_02:262](tf_restamp_02/launch.log) | planner_server | past/INFO | Before start | 1.548000 | 2.222000 | 674.000 | base_link → map |
| [tf_restamp_02:263](tf_restamp_02/launch.log) | planner_server | past/INFO | Before start | 2.052000 | 2.222000 | 170.000 | base_link → map |
| [tf_restamp_02:355](tf_restamp_02/launch.log) | controller_server | future/ERROR | During mission | 43.128000 | 43.103000 | 25.000 | map → odom |
| [tf_default_03:339](tf_default_03/launch.log) | controller_server | future/ERROR | During mission | 24.228000 | 24.200000 | 28.000 | map → odom |
| [tf_default_03:381](tf_default_03/launch.log) | controller_server | future/ERROR | During mission | 56.664000 | 56.600000 | 64.000 | map → odom |
| [tf_restamp_03:259](tf_restamp_03/launch.log) | planner_server | past/INFO | Before start | 0.576000 | 2.222000 | 1646.000 | base_link → map |
| [tf_restamp_03:260](tf_restamp_03/launch.log) | planner_server | past/INFO | Before start | 1.080000 | 2.222000 | 1142.000 | base_link → map |
| [tf_restamp_03:262](tf_restamp_03/launch.log) | planner_server | past/INFO | Before start | 1.584000 | 2.222000 | 638.000 | base_link → map |
| [tf_restamp_03:263](tf_restamp_03/launch.log) | planner_server | past/INFO | Before start | 2.088000 | 2.222000 | 134.000 | base_link → map |
| [tf_restamp_03:349](tf_restamp_03/launch.log) | controller_server | future/ERROR | During mission | 41.868000 | 41.843000 | 25.000 | map → odom |
| [tf_restamp_03:393](tf_restamp_03/launch.log) | controller_server | future/ERROR | During mission | 74.088000 | 74.084000 | 4.000 | map → odom |
| [tf_restamp_03:437](tf_restamp_03/launch.log) | controller_server | future/ERROR | During mission | 106.344000 | 106.328000 | 16.000 | map → odom |
| [tf_default_diag_01:363](tf_default_diag_01/launch.log) | controller_server | future/ERROR | During mission | 48.060000 | 48.002000 | 58.000 | map → odom |
| [tf_default_diag_01:406](tf_default_diag_01/launch.log) | controller_server | future/ERROR | During mission | 80.424000 | 80.402000 | 22.000 | map → odom |
| [tf_restamp_diag_01:262](tf_restamp_diag_01/launch.log) | planner_server | past/INFO | Before start | 1.008000 | 2.225000 | 1217.000 | base_link → map |
| [tf_restamp_diag_01:263](tf_restamp_diag_01/launch.log) | planner_server | past/INFO | Before start | 1.512000 | 2.225000 | 713.000 | base_link → map |
| [tf_restamp_diag_01:264](tf_restamp_diag_01/launch.log) | planner_server | past/INFO | Before start | 2.016000 | 2.225000 | 209.000 | base_link → map |

For future, the difference is request time − latest TF; for past, earliest TF − request time; for age_detail, Data time − Transform time. These differences are the missing time coverage of the query, not independently measured network transport delays.

Other ERROR/FATAL types and behavioural-failure WARNs (including Spin collision warnings, follow-up output after navigation failures and shutdown-phase process errors) are listed below; the full line-by-line content is in [analysis.json](analysis.json).

| Node and normalised message | default formal | restamp formal | Diagnostic total |
| --- | --- | --- | --- |
| async_slam_toolbox_node: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| behavior_server: Collision Ahead - Exiting Spin | 0 | 4 | 0 |
| behavior_server: [spin] [ActionServer] Aborting handle. | 0 | 4 | 0 |
| behavior_server: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| behavior_server: spin failed | 0 | 4 | 0 |
| bt_navigator: Goal failed | 6 | 6 | 2 |
| bt_navigator: [navigate_to_pose] [ActionServer] Aborting handle. | 6 | 6 | 2 |
| collision_monitor: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| controller_server: Failed to make progress | 1 | 1 | 6 |
| controller_server: [follow_path] [ActionServer] Aborting handle. | 8 | 7 | 8 |
| controller_server: process exit -2 (shutdown=True) | 1 | 0 | 0 |
| gz: process exit -11 (shutdown=True) | 3 | 3 | 2 |
| lifecycle_manager: process exit 255 (shutdown=True) | 1 | 0 | 0 |
| observation_markers: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| opennav_docking: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| planner_server: process exit -2 (shutdown=True) | 1 | 0 | 0 |
| robot_state_publisher: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| route_server: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| smoother_server: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| target_mapper: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| trace_recorder: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| velocity_smoother: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| waypoint_follower: process exit -2 (shutdown=True) | 0 | 1 | 0 |
| wheel_odometry: process exit -2 (shutdown=True) | 0 | 1 | 0 |

| TF message filter information | default formal | restamp formal | Diagnostic total |
| --- | --- | --- | --- |
| planner_server:filter_before_cache | 10 | 11 | 4 |

Filter queue_full / before_cache messages are counted separately from explicit TF extrapolation exceptions and cannot be equated one by one with navigation failures.

## 4. Two separate diagnostics: difference between receive time and timestamp for each TF link

The diagnostic script [tf_receipt_probe.py](tools/tf_receipt_probe.py) only passively subscribes to dynamic `/tf` (and the ROS simulation clock `/clock`); it does not query TF, publish control or read ground truth. The receive time is the ROS simulation time inside the probe callback, with each raw value kept. To exclude the startup/shutdown phases, the table below uses the window from C's mission start_sim_time to end_sim_time; full startup-period statistics are saved separately in analysis.json.

Definition: **signed timestamp age = simulation time on receipt − TF timestamp**. A negative value means the TF carries a future timestamp; it cannot be interpreted as negative network delay or higher localization accuracy; the probe's own scheduling also affects this measurement.

| Run | TF link | Samples | Mean ms | Max ms | Min ms | Median ms | P95 ms | Positive-age samples | Future-stamp samples |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | map->odom | 5711 | -83.691 | 31.000 | -197.000 | -83.000 | 10.000 | 473 | 5238 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | odom->base_footprint | 3367 | 0.003 | 9.000 | 0.000 | 0.000 | 0.000 | 1 | 0 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | map->odom | 10020 | -1999.712 | -1997.000 | -2000.000 | -2000.000 | -1997.000 | 0 | 10020 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | odom->base_footprint | 5567 | 0.001 | 3.000 | 0.000 | 0.000 | 0.000 | 1 | 0 |

The maximum interval between adjacent TF receive callbacks is also listed, to avoid misreading "small age on receipt" as publishing/receiving always being continuous; the monotonic wall clock is used only for probe diagnostics and is not part of the mission budget.

| Diagnostic run | TF link | Max simulated receive interval ms | Max wall-clock receive interval ms |
| --- | --- | --- | --- |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | map->odom | 3441.000 | 3442.102 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | odom->base_footprint | 45.000 | 45.934 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | map->odom | 21.000 | 24.064 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | odom->base_footprint | 39.000 | 41.725 |

| Diagnostic run | TF link | Receive times before/after the longest interval s | Previous message timestamp s | Next message timestamp s |
| --- | --- | --- | --- | --- |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | map->odom | 116.751 / 120.192 | 116.801 | 120.200 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | odom->base_footprint | 81.612 / 81.657 | 81.612 | 81.648 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | map->odom | 128.010 / 128.031 | 130.010 | 130.031 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | odom->base_footprint | 190.476 / 190.515 | 190.476 | 190.512 |

The two raw sample files are `tf_default_diag_01_tf_receipts.jsonl` and `tf_restamp_diag_01_tf_receipts.jsonl`. The diagnostic runs add subscription/callback load and are not mixed into the summary of the six formal runs.

## 5. B recorder and localization error

| Run | Recorder state | Pose rows | Invalid map poses over the whole run | Invalid/total rows in mission window | Invalid rate in mission window % | Structurally abnormal rows | Recorder TF log lines |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | closed | 3584 | 160 | 154/3483 | 4.421 | 0 | 0 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | closed | 3291 | 65 | 6/3133 | 0.192 | 0 | 0 |
| [tf_default_02](tf_default_02/experiment_check.json) | closed | 3206 | 230 | 222/3116 | 7.125 | 0 | 0 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | closed | 3516 | 70 | 11/3356 | 0.328 | 0 | 0 |
| [tf_default_03](tf_default_03/experiment_check.json) | closed | 3470 | 172 | 164/3383 | 4.848 | 0 | 0 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | closed | 3225 | 70 | 11/3067 | 0.359 | 0 | 0 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | closed | 3454 | 167 | 157/3367 | 4.663 | 0 | 0 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | closed | 5730 | 59 | 0/5567 | 0.000 | 0 | 0 |

"Structurally normal" only means the CSV parses and the required values are finite; empty map coordinates when map_valid=false are B's design. It does not mean every row has a valid map pose. B's trace_recorder.lookup catches TransformException and returns None, **without printing the exception**, so zero log lines cannot prove zero TF query failures. Judge by invalid_reason, metadata counts and the valid rate in the mission window together.

| Run | All invalid reasons and counts |
| --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 159, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 65} |
| [tf_default_02](tf_default_02/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 229, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 70} |
| [tf_default_03](tf_default_03/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 171, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 70} |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 166, 'recorder_stopped_before_tf': 1} |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | {'tf_unavailable_at_sample_stamp': 58, 'recorder_stopped_before_tf': 1} |

| Run | Invalid/total rows before mission start | Invalid/total rows after mission end |
| --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | 5/78 | 1/23 |
| [tf_restamp_01](tf_restamp_01/experiment_check.json) | 59/142 | 0/16 |
| [tf_default_02](tf_default_02/experiment_check.json) | 7/74 | 1/16 |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | 59/142 | 0/18 |
| [tf_default_03](tf_default_03/experiment_check.json) | 7/74 | 1/13 |
| [tf_restamp_03](tf_restamp_03/experiment_check.json) | 59/142 | 0/16 |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | 9/75 | 1/12 |
| [tf_restamp_diag_01](tf_restamp_diag_01/experiment_check.json) | 58/141 | 1/22 |

Localization error: **not measured**. The existing offline localization evaluation needs an independent ground-truth trajectory, and no run-time ground truth was collected this time; comparing B's odom/map trajectories against each other cannot replace an independent error. The valid record rate only partly shows whether the trajectories can be used for evaluation, and cannot prove that restamp does not affect trajectory accuracy.

## 6. Failures, invalid runs and what was kept

| Run | Experimental validity | Failure/termination notes |
| --- | --- | --- |
| [tf_default_02](tf_default_02/experiment_check.json) | Valid; included in the corresponding statistics | recovery_limit; standstill verified |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | Valid; included in the corresponding statistics | recovery_limit; standstill verified |

Only parameter errors or invalid launches are rerun under a new ID; condition-related TF/recovery failures are not discarded or replaced by reruns. All logs, maps, parameter read-backs and failure results are kept, and existing run directories were not overwritten. If Gazebo reports -11 during shutdown, it is listed in the other-errors table and should be viewed separately from faults during the mission.

| Run | Reason for entering recovery/reaching the limit | Spin terminal states and counts |
| --- | --- | --- |
| [tf_default_01](tf_default_01/experiment_check.json) | {'sensor_or_tf_stale': 2} | {'status=4,error=0,cancel_requested=False': 5, 'status=5,error=0,cancel_requested=True': 1} |
| [tf_default_02](tf_default_02/experiment_check.json) | {'sensor_or_tf_stale': 3, 'recovery_limit': 1} | {'status=4,error=0,cancel_requested=False': 4} |
| [tf_restamp_02](tf_restamp_02/experiment_check.json) | {'sweep_timeout': 3, 'recovery_limit': 1} | {'status=4,error=0,cancel_requested=False': 2, 'status=6,error=703,cancel_requested=False': 4} |
| [tf_default_03](tf_default_03/experiment_check.json) | {'sensor_or_tf_stale': 3} | {'status=4,error=0,cancel_requested=False': 4} |
| [tf_default_diag_01](tf_default_diag_01/experiment_check.json) | {'sensor_or_tf_stale': 2} | {'status=4,error=0,cancel_requested=False': 5} |

Spin failures have no dedicated core event and enter recovery through the existing timeout; therefore recovery_limit cannot be attributed automatically to TF, and the overall run cannot be judged only by the number of NavigateToPose 102 errors.

## 7. Conclusions, inferences and limitations

**The data show directly: no reduction in 102 navigation aborts was observed this time.** In the six formal runs, default sent 20 navigation goals, with 13 successes, 6 aborted with 102 and 1 actively cancelled; restamp sent 17, with 11 successes, 6 aborted with 102 and 0 actively cancelled. Excluding active cancellations, that is 6/19 (31.6%) and 6/17 (35.3%). The median number of 102 errors per run is 2 for both; this is not a statistical test, and the 7/7 successes in the single restamp diagnostic run cannot overturn the formal run results.

**The two failure mechanisms need to be separated.** The default formal runs triggered 9 `tf:stale_or_future` health events in total, and the second run reached the recovery limit because of them; the restamp formal runs had no such health event, but in the second run Spin aborted with 703 four times in a row, with the log `Collision Ahead - Exiting Spin`, and the run then reached the recovery limit through the existing core timeout logic. This is a kept behavioural failure; the safety distance, sweep and recovery parameters were not changed to avoid it. Both groups ended with exploration exhausted as expected in 2/3 runs; the final standstill of all eight runs was cross-checked against B's wheel odometry. Times and distances include runs that failed early, so shorter times or less travel cannot be interpreted as improved efficiency.

**Separate diagnostics point to the availability of map→odom, but did not determine the internal root cause.** In the default diagnostic run, that link received no new samples during simulation time 116.751–120.192 s, a gap of 3.441 s (about 3.442 s wall clock); the previous TF timestamp was 116.801 s. This gap covers C's TF health warning at 119.001 s. Over the same period, the maximum receive interval of odom→base_footprint over the whole mission was only 45 ms, with a maximum timestamp age on receipt of 9 ms. This observation therefore does not support attributing the seconds-long gap to B's wheel odometry TF; the map→odom publishing/transport chain should be checked first.

In the restamp diagnostic run, the maximum receive interval was 21 ms for map→odom and 39 ms for odom→base_footprint; but the map→odom timestamps were on average about 1999.712 ms ahead of the receive time, i.e. future timestamps, which cannot be interpreted as network or computation delay dropping by two seconds. That run did not reproduce the long gap; with only one diagnostic run each, it is impossible to distinguish SLAM internal computation/lock waits, thread scheduling, the publishing process and the transport path, nor can it be said that all 102 errors in the formal runs were caused by the same mechanism. All 12 controller_server future exceptions in the formal runs were queries between map and odom, with time-coverage gaps of 4–64 ms for default and 4–25 ms for restamp; restamp also had 12 planner_server past logs, all before the mission started.

**The effect on B's trajectory evaluation is not "none at all".** All eight `poses.csv` files parse, the required values are finite, and the recorder ended as `closed`. The median rate of invalid map poses within the formal mission window was 4.848% for default and 0.328% for restamp; but before the mission started, restamp had 59 rows of invalid map poses in every run, versus 5–7 rows for default. In this round restamp had better record availability during the mission segment, together with a larger startup gap; this cannot be used to judge that positions were more accurate or that time correspondence was unbiased. The recorder silently catches TF query exceptions, so the absence of TF query errors in its log does not mean there were no invalid poses. Independent localization error was **not measured**.

This time there were no parameter mismatches, launch failures or probe failures; all eight runs are valid experimental observations, and no invalid runs were rerun. The two formal mission failures and all shutdown-phase process logs are kept. All eight Gazebo instances exited with -11 after receiving SIGINT at the end of the trial; some nodes also showed -2 or 255 during shutdown. These happened after C had saved the results and verified standstill, and B's metadata were all eventually closed, so they are listed separately as shutdown-phase issues; they were not counted as navigation/TF run failures, and existing measurements were not replaced with new runs.

Shared limitations: branch map only, 3 runs per group; random seeds not controlled; two parameters changed at once, so their individual effects cannot be separated; autonomous routes change with failures; only one diagnostic run each, with observation load; timestamp age on receipt does not equal computation/network delay; independent localization error not measured. No direct causal comparison is made with the 18/18 result using the simulation's built-in odometry.

## 8. Short summary that can be forwarded to B (at most 8 lines)

```text
Using the same B wheel odometry stack and changing only restamp_tf and transform_timeout, I ran 3 formal runs per group, alternating.
102 aborts: default 6/19, restamp 6/17 (active cancellations excluded from the denominator); no reduction was observed this time.
default had 9 TF health warnings; restamp had none, but one run reached the recovery limit because of Spin 703 collision warnings.
In the separate diagnostics, default's max map→odom receive interval was 3.441 s and odom→base 45 ms; restamp's were 21/39 ms.
restamp's map→odom timestamps lead by about 2 s; this is not proof of better localization accuracy or real processing delay.
Median invalid map pose rate in the B recorder's mission segment was 4.848%/0.328%, but restamp missed more at startup; localization error not measured.
All eight runs verified standstill; small sample, seeds not controlled; diagnostic clues point to map→odom availability, internal root cause not yet confirmed.
```

Re-checking entry points: [raw analysis](analysis.json), [per-run metrics CSV](run_metrics.csv), [version and parameter evidence](provenance.json), [final integrity check](final_integrity.json). This round did not modify B/A, mission logic, mission default parameters or the work log; nothing was committed, pushed, or sent to teammates.
