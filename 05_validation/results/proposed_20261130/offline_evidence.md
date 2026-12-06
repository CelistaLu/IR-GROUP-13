# Basis for the historical information value of ordinary frontiers and en-route reachability

## Threshold statistics

For eight specified runs in `results/`, sent ordinary frontier navigations are identified by the `sent` records in `nav_goals.jsonl` and checked against the `SEND_NAV` tokens and goals in `transitions.jsonl`. Each token counts as a separate leg, including new tokens issued when resuming the same goal. The minimum hold time is counted from `SEND_NAV`, as the state machine does. TICKs in `events.jsonl` are paired one by one with the corresponding transitions by dispatch order and time, keeping TICKs that have reached 5 s, are still in NAVIGATING before and after processing, and are not suppressed by a higher-priority event in the same batch. V is the TICK's `current_gain_m2`. For the motionfix series, the gain-cache goal ID and token recorded in the TICK are also checked. Old cp TICKs lack these two fields and are assigned by the state machine's active navigation leg.

The actual ROS action `sent` is 0.198–0.801 s later than the core start. If the window from 5 s after the ROS send to the first cancellation request or action terminal state were used directly, the two groups would have only 1,635 and 575 samples, and cp_loop_02 would also miss one navigation leg that meets the core hold time. On this batch of data the two measures give the same number of legs hit at all four thresholds.

The quantiles of V are computed over all valid TICKs, so longer navigation legs contribute more samples. Each threshold column counts by leg: a leg counts once if V is strictly below the threshold at least once. Quantiles use linear interpolation, and all units are m². Neither group has missing, negative or non-finite V in the sampling window, and no gain-cache attribution mismatch was found in the motionfix series. It can be recomputed by running `python -B offline_gains.py` from this directory.

| Run | Ordinary frontier legs | Legs reaching 5 s with samples | TICKs | V min / Q1 / median / Q3 / max | < 0.12 | < 0.25 | < 0.5 | < 1.0 |
|---|---:|---:|---:|---|---:|---:|---:|---:|
| motionfix_branch_01 | 5 | 5 | 274 | 0 / 0.038 / 0.043 / 1.058 / 1.328 | 5 | 5 | 5 | 5 |
| motionfix_loop_01 | 8 | 8 | 423 | 0 / 0.023 / 0.143 / 1.143 / 1.638 | 7 | 8 | 8 | 8 |
| motionfix2_branch_02 | 3 | 3 | 128 | 0 / 0.123 / 0.730 / 1.300 / 1.368 | 2 | 3 | 3 | 3 |
| motionfix2_loop_01 | 10 | 10 | 454 | 0 / 0.045 / 0.438 / 0.545 / 2.183 | 8 | 8 | 9 | 10 |
| motionfix2_loop_02 | 6 | 6 | 411 | 0 / 0.060 / 0.413 / 0.983 / 2.243 | 6 | 6 | 6 | 6 |
| **motionfix series total** | **32** | **32** | **1,690** | **0 / 0.040 / 0.353 / 0.916 / 2.243** | **28** | **30** | **31** | **32** |
| cp_branch_01 | 6 | 4 | 157 | 0 / 0.038 / 0.798 / 1.335 / 1.350 | 4 | 4 | 4 | 4 |
| cp_loop_01 | 9 | 7 | 241 | 0 / 0.033 / 0.330 / 0.495 / 1.938 | 5 | 6 | 7 | 7 |
| cp_loop_02 | 6 | 6 | 203 | 0 / 0.040 / 0.328 / 0.969 / 2.278 | 4 | 4 | 5 | 5 |
| **cp series total** | **21** | **17** | **601** | **0 / 0.035 / 0.343 / 0.815 / 2.278** | **13** | **14** | **16** | **16** |

Provisionally take **T = 0.25 m², frozen after the pilot**. Based on the motionfix series, raising it from 0.12 to 0.25 adds two navigation legs that might trigger reassessment. Raising it from 0.25 to 0.5 adds only one more leg, while excluding alternatives with expected gain in [0.25, 0.5). The cp series was affected by WSL clock jump-backs and TF problems and is listed separately for reference. Moments briefly below the threshold may fall between two actual strategy evaluations. The historical logs did not save the full candidates and reachability on the same map for each TICK, so the actual number of switchable legs cannot be reconstructed, nor can gains be estimated from it. [cp run report](../class_position_20261129/validation.md) · [clock investigation](../wsl_clock_source_20261129/README.md)

## Jazzy planner preemption

In WSL, `dpkg-query -W` shows `ros-jazzy-nav2-planner` at `1.3.13-1noble.20260921.031801`, `ros-jazzy-nav2-util` at `1.3.13-1noble.20260921.024419`, and `ros-jazzy-nav2-bt-navigator` at `1.3.13-1noble.20260921.031756`. The installed planner binary package does not contain `planner_server.cpp`, so the implementation at the upstream tag of the same version is used for comparison.

1. `PlannerServer` registers `compute_path_to_pose` to `computePlan()`. After waiting for the costmap to be ready, this function checks for a goal to preempt, and `getPreemptedGoalIfRequested` calls `accept_pending_goal()` when the preempt flag is true. [Navigation2 1.3.13 planner_server.cpp](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_planner/src/planner_server.cpp)
2. Lines 205–215 of the local `/opt/ros/jazzy/include/nav2_util/nav2_util/simple_action_server.hpp` handle new requests while a goal is active, and lines 363–380 abort the still-active current goal when accepting the pending one. Whether the original request is preempted depends on the timing of request arrival and processing; the two clients share this action, and either one may be the one that gets aborted. [Navigation2 1.3.13 simple_action_server.hpp](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_util/include/nav2_util/simple_action_server.hpp)
3. Lines 13–21 of the local default behaviour tree `navigate_to_pose_w_replanning_and_recovery.xml` place `ComputePathToPose` under a 1 Hz `RateController`, and the recovery branch can clear the global costmap and retry. [Navigation2 1.3.13 default navigation behaviour tree](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)

Therefore en-route alternative selection uses the shared frontier module's safety-grid connectivity (`distances >= 0` from the robot to the candidate cell), with the path length estimated from that grid path. Baseline still does the Nav2 pre-check during normal point selection. After a switch takes effect, the new navigation request uses Nav2 normally; if navigation fails, `NAV_FAILED` triggers reselection as before. The preemption basis comes from the source; this round did not measure the actual preemption frequency or online reachability.
