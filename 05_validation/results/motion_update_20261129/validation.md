# Validation of part C motion and wall view, 2026-11-29

**The offline estimate triggered the 600-second stop condition.** Of five trajectories, four exceeded the budget in mission time even before the margin was added, including the two branch trajectories after the clock fix. This round therefore paused before the online phase. No new simulation was started on branch or loop, and the numbers of online runs and online failures are both zero. The durations, wall lengths and sign counts below come from replaying historical logs.

## Staged validation

| Source version | State machine and sign geometry | Frontier and viewpoints | Registration | ROS adapter and test scripts | Total |
|---|---:|---:|---:|---:|---:|
| Before the change | 69 | 41 | 16 | 46 | 172/172 |
| Changes 1–4 only | 86 | 45 | 16 | 51 | 198/198 |
| Including change 5 | 91 | 55 | 16 | 60 | 222/222 |

All three formal records loaded C's source directly in the WSL/Jazzy environment, using real ROS message types and simulated action receipts, with zero skips. The first baseline command was affected by Windows/WSL quoting, discovered the wrong directories and produced 7 import errors. Before any source edit, 172/172 was reproduced with the four discovery directories specified explicitly. Both baseline outputs are kept. [First discovery failure](baseline.log) · [formal baseline](baseline_source.log) · [changes 1–4](phase14_01.log) · [final unit tests](phase5_node_02.log)

## Motion changes and implementation choices

- After the shared state machine is ready, the robot does one full rotation at the spawn point. If the opening sweep or an ordinary viewpoint sweep is interrupted by a sign, a full sweep is redone. If a sweep fails, a point is selected directly; if a sweep times out, it is first cancelled and standstill is verified. The sweep deadline is 20 s.
- C's test launch script copies B's simulation directory for each run, and in the copy changes `max_rotational_vel` under `behavior_server` to 0.5 rad/s, keeping `min_rotational_vel=0.4`. Unit tests check the copied content file by file. **Syncing this rotation speed into the team's formal launch flow needs A's and B's agreement.** The scope here is the Spin action; the everyday navigation controller has its own angular velocity parameters.
- Turning uses B's map coordinates of the triggering observation, the map→base_footprint TF after standstill, and the camera translation offset. The node sends the shortest relative angle and skips it within 8°. After success or action failure, it passes the action terminal state and a fresh-odometry standstill barrier before starting the full 10-second confirmation window. The evidence must still come from different frames captured within the window. If no cancellation acknowledgement is received, the original recovery flow is entered.
- My implementation choice is to count attempts by actually started confirmation windows. The class, estimated position, robot pose at failure, number of attempts and revisit state are recorded separately. By default each sign gets at most 4 attempts per run, and each stop at most one extra 8° offset. The outline a vertical sign face may occupy under unknown yaw is used to conservatively check the horizontal and vertical fields of view. Retriggering requires both 0.2 m of translation and a 2-second wait. A trusted ID without coordinates can be confirmed and is counted by trusted ID. The mode that associates by class and position requires valid coordinates.
- A revisit preferably moves 0.2 m closer to the sign along the original line of sight, and backs off if too close. The camera offset is included in the minimum distance; both the displaced point and the in-place fallback must satisfy safety-grid connectivity, a distance of at least 1 m, and the Nav2 path check. In-place angle changes, revisits and wall view are all bound by the total mission budget and the stall deadline.
- **Wall view is an extension beyond the method part of the proposal, placed in the state machine and node shared by Baseline and the future Proposed.** Wall view reads the online occupancy grid and distinguishes the two sides of a wall by the normal pointing from the position towards free space. The real online marking path uses unique fresh images and the TF at their exposure time. Goals are ranked by new visible wall length divided by 1 plus 0.5 times the grid path length. Each local wall segment is tried at most 2 times, each viewing pose only once, and at most 40 points in total. Navigation sends the arc's starting heading, and after arrival the robot sweeps +40°; if interrupted, it first restores the starting heading. The switch is the ROS parameter `wall.enabled`, on by default; setting it to `false` still keeps the revisits from changes 1–4.
- The order is ordinary frontiers and the existing laser cleanup, pending revisits, then wall viewpoints. The remaining wall value is stored in metres in the goal data, and the ROS log and summary distinguish sent, arrived, rejected and reason, total wall length, seen, abandoned and remaining. Tests cover several consecutive planning rejections, new revisits added during wall view, resumed goals, the switch turned off, and isolation from laser history. To keep the full-list acceptance measure of the old search, the test script adds `--motion-validation` for this round's motion acceptance.

## Offline estimate and ground-truth evaluation

| Historical run | Total wall length / seen on the original trajectory, m | Viewpoints that can be scheduled | Extra grid travel, m | Wall view time alone, s | Estimated mission, s | Plus 60 s margin | Still unseen after ideal execution, m¹ | Signs with a valid view on the original trajectory |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| cp_branch_01 | 31.27 / 10.64 | 40 | 56.00 | 308 | 522 | 582 | 1.30 | 2/3 |
| cp_loop_01 | 61.89 / 8.49 | 40 | 68.00 | 369 | 652 | 712 | 8.76 | 0/6 |
| cp_loop_02 | 61.19 / 7.24 | 40 | 80.65 | 490 | 763 | 823 | 9.92 | 0/6 |
| tf_clockfix_01 | 31.91 / 11.91 | 38 | 73.75 | 435 | 699 | 759 | 0.99 | 1/3 |
| tf_clockfix_02 | 30.80 / 8.38 | 35 | 65.10 | 382 | 638 | 698 | 1.03 | 1/3 |

¹ Unseen includes abandoned. The estimated abandoned lengths of the five trajectories are 0.20, 0.25, 0.25, 0.10 and 0.15 m in order. The three cp trajectories hit the 40-point cap. The two after the clock fix ended with usable candidates exhausted. The viewpoint count is the number of points the model can schedule.

Each trajectory uses that run's final SLAM grid, valid B map poses, C's mission time window and camera health records. It is replayed at C's roughly 5 Hz mission tick, with camera freshness constrained by B's diagnostic frames carrying exposure times; the historical diagnostics saved only some camera frames. A recomputation using only verifiable exposure samples, 215, 287, 281, 230 and 219 frames for the five runs, gives seen wall lengths of 9.95, 7.75, 6.55, 11.18 and 7.93 m and the same counts of signs with a valid view. The exact online exposure TF of each historical frame and the grid version at the time cannot be fully reconstructed.

The criterion uses an optical-axis depth of 1.0–1.4 m for the offset camera, horizontal ±18°, an angle to the surface normal ≤50°, and a check for grid line-of-sight occlusion. Ground-truth sign face centres and normals, transformed by the historical fixed spawn point, are used only for offline scoring. Counted as "each sign in each run", the three cp runs have 2/15 with a valid view, both from ELECTRIC and VALVE on branch. The two clock-fixed runs each have only ELECTRIC valid. All three cp runs were disturbed by clock jump-backs and TF problems, the sample is small and seeds were not controlled. Geometric validity and recognition success are two independent metrics.

The time model uses the actual total duration of each historical mission, adds back the original slower sweeps integrated from B's wheel odometry, and includes the opening full rotation. The 27 successful navigation legs give per-run effective translation speeds of 0.225–0.278 m/s. Small arcs are taken as 40° / 0.5 rad/s, plus the historical per-point low-speed dwell of 0.14–1.22 s, a fixed sweep overhead of 0.34–0.44 s and a point-selection overhead of 0.68–0.78 s. Safety-grid travel is recomputed from the previous goal in greedy order, assuming planning succeeds and the ideal starting pose is reached. The prediction only adds seen wall length on the small arc at the destination; extra coverage on the way may reduce the number of points; arrival error, planning rejections, dropped camera frames and new detections would also change the result.

I also list the situational cost brought by the motion changes separately, including two alignments of about 33°, one in-place retry and one revisit; the revisit detour uses the median of two successful navigation legs from this history. The two clock-fixed trajectories without a detector additionally count two confirmation waits. This item is 45, 51, 48, 75 and 74 s for the five runs. The table finally keeps a separate 60 s margin. Even with the whole situational cost and margin removed, `cp_loop_02` is still about 715 s. The median arrival heading error of the 27 historical successful navigations is about 12.6°, which can affect the range actually seen by the small arc. [Per-point data, samples and assumed values](offline_01.json) · [reproducible estimation script](offline_estimate.py)

## Online validation status

| Item | Result this round |
|---|---|
| `live.sh --test search` on branch / loop | Neither started because of the budget gate; no new run IDs, no failed runs |
| Windows clock gate, `rebuild.sh`, per-file SHA256 check of the install | Online phase paused, not yet executed; the current test results correspond to the source |
| Full opening sweep, re-sweep after interruption, sweep timeout, 0.5 rad/s command and odometry | Not validated online. The acceptance tool presets a command value error of 0.00001 rad/s and a wheel odometry error of 0.05 rad/s |
| Turning offset <10° after standstill, offset retry, per-entity counting, revisit, redoing the small arc after interruption | Not validated online |
| Termination reason, verified_stop, TF navigation error 102, actual wall counts and lengths, comparison of new and old signs | Not validated online. There is no spin_actual_params.log or summary.json for this round |

## Files and old test cases

16 source and test files differ in total. The mission state machine directory involves `state_machine.py`, `sign_motion.py`, `test_state_machine.py` and `test_sign_motion.py`. The frontier directory involves `frontier_selector.py`, `revisit.py`, `wall_view.py` and the tests for the latter two. The ROS package involves `node.py`, `support.py`, `run_live_test.py`, `record_motion_samples.py`, `test_action_adapter.py`, `test_identity_workflow.py` and `test_simulation_copy.py`. [Directory before the change](before/) · [full source diff](source.diff) · [per-file hashes](change_manifest.json)

The table below lists every existing test method that was adjusted. The shared `navigate` fixture also explicitly completes the startup sweep, so the existing navigation cases still start from the required state.

| Original test name (test_ omitted) | Reason for the change |
|---|---|
| candidate_during_selection_requires_idle_cancel_ack | Triggers the candidate during point selection after the opening sweep finishes, keeping the stop assertion |
| retry_cooldown_then_long_cooldown_never_abandons_id | Renamed; checks that the same entity needs translation and a short cooldown, a cap of 4, and that the same class at a different position can still trigger, replacing the original 10/60 s rule |
| interrupted_sweep_is_repeated_after_failed_confirmation_and_recovery | Checks one failure from the entity ledger and still verifies returning to the original sweep |
| registration_rejection_counts_failure | Verifies from the entity ledger that a registration rejection and duplicate receipts count only once |
| confirmation_timeout_enters_resume | Verifies confirmation timeout and resume from the entity ledger |
| late_confirmation_success_is_failure | Verifies from the entity ledger that a success receipt after timeout is treated as failure |
| sensor_loss_during_confirmation_counts_one_failure_on_recovery | Checks the ledger failure time and that only one failure is counted after recovery |
| no_goal_bounded_rechecks_are_incomplete | Tests the no-goal reselection cap after the startup sweep completes |
| duplicate_no_goal_does_not_consume_recheck_budget | Obtains a real selection token after the startup sweep, then verifies duplicate receipts |
| budget_priority_in_every_active_state_and_cancel_phase | Enumerates the new TURNING and all active states to keep budget priority |
| sensor_recovery_from_init_selection_and_resume | Enters point selection after the startup sweep, then injects the fault for that phase |
| heterogeneous_hashable_ids_including_none | Supports historical trusted IDs without coordinates, including None, and checks the ledger instead |
| transition_records_include_phase_actions_event_time_reason | One more transition in the history because of the opening sweep completing; expected 4→5 |
| many_navigation_failures_do_not_hit_recovery_limit | Completes the opening sweep first, then sends six navigation failures |
| navigation_failures_remain_bounded_by_stagnation | Builds consecutive navigation failures starting from the end of the opening sweep |
| selection_timeout_is_bounded_by_recovery | Triggers the selection timeout after entering point selection |
| repeated_blocked_sweeps_never_reach_recovery_limit | Completes the opening sweep first, then verifies that the original ordinary viewpoint is repeatedly refused |
| failed_sweep_does_not_count_as_progress | Enters an ordinary viewpoint before simulating a failed sweep, verifying the stall decision |
| class_counts_complete_with_only_generated_csv_ids | Completes the first rotation first, keeping the multi-instance registration and CSV identity assertions |
| noisy_first_sighting_costs_one_attempt_not_a_slot | Adds coordinate events and the standstill process, verifying that after a failure the slot can be released to a same-class sign at a different position |
| core_slot_busy_tracks_candidate_cooldown_and_receipt | Renamed; verifies occupancy during turning, braking, retries and registration receipts, and release afterwards |

The 91 protected files checked this time cover A/B-related source and configuration and C's laser cleanup and progress documents, and their hashes match. This report separately saves this round's validation results.
