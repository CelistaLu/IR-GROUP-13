# C → B / D: strategy parameters, launch commands and mission rules (2026-12-03)

For B and D to run the batch experiments. C is responsible for explaining the strategies and analysing anomalies; batch runs are the responsibility of B and D.

- **The current version is version 4, `4749fd1`**, replacing version 3, `25c3d6f`. Far confirmations serve only as a fallback; the detailed rules are in §4.1, §5.4 and §4.1–4.2 of the branch README. [Version 4 freeze manifest](../c_freeze_20261203_v4/README.md)
- All results come from Gazebo simulation, not a physical robot.
- Workspace update, rebuild (colcon build) and per-run checks are in the `README_for_D.md` that comes with the version 4 handoff package.
- **Correction.** In the version 3 freeze notes and the instructions for D, C wrote that the position error requirement was still unclear. On 12-03 the group settled the rules in §8.1: the number of matches with error ≤10 cm is primary, reported together with the number of matches ≤25 cm and the runtime registration count. The ground-truth file for blocked is in §8.3.

## 0. Conclusions first

1. **Version 4 only stores far confirmation results as provisional and tries near registration first.** Signs still lacking a near registration at mission end use fallback registration. Runs of version 1 `ab5b10d`, version 2 `df89566` and version 3 `25c3d6f` are each counted separately, and version 4 forms another batch.
2. **The launch commands of Baseline and Proposed differ only in the single `--strategy` argument.** I compared the `run_context.json` of the 5 most recent runs (1 smoke run with the pinned versions, plus 2 branch and 2 blocked runs of the 12-01 S1 regression). Of the 109 mission parameters, only these differ: `strategy`, the 6 `proposed.*` that only Proposed reads, `scene`, `run_id`, and `slam_params_file`, which was passed via the entry point on 12-01. Everything else is identical.
3. **Version 4 uses frozen parameters (`4749fd1`).** It keeps the 2.5 m range gate, the 60° angle gate and the near and far budgets of 4 each per sign. Provisional storage and fallback registration are fixed behaviours shared by both strategies, with no new parameters.

## 1. Launch commands

Run from the clone root. One command per strategy, differing only in `--strategy`, `--run-id` and `--domain`:

```bash
bash 03_src/ros/g13_mission/scripts/live.sh --test search --motion-validation \
  --scene loop --strategy baseline --detector continuous --record-slam-inputs \
  --run-id d_loop_baseline_01 --domain 211 --log-root /path/to/d_runs

bash 03_src/ros/g13_mission/scripts/live.sh --test search --motion-validation \
  --scene loop --strategy proposed --detector continuous --record-slam-inputs \
  --run-id d_loop_proposed_01 --domain 212 --log-root /path/to/d_runs
```

**Options:**

| Option | Requirement | Notes |
|---|---|---|
| `--test search --motion-validation` | Required | Full sign-search mission. `--motion-validation` only changes the test entry point's pass criterion and records extra motion samples; it does not change mission behaviour |
| `--detector continuous` | Required | A's continuous detector `18ed6ef` |
| `--scene` | Required | `branch`, `loop` or `blocked` |
| `--strategy` | Required | `baseline` or `proposed`; this is the only difference between the two groups |
| `--run-id`, `--domain` | New for every run | A duplicate run-id is refused; with a repeated domain, messages from leftover processes of the previous run may leak into the new run |
| `--record-slam-inputs` | Recommended | Records the SLAM input bag (6–17 MiB per run). C needs it for replay analysis when SLAM jumps or duplicate registrations occur |
| `--slam-params-file` | **Do not use** | B `60116ee`'s `slam.yaml` is already S1 |
| `--no-wall-view` | **Do not use** | Turns off the camera wall re-look shared by both strategies; the results cannot be compared with other runs |
| `--wall-limit` | Usually unchanged | Wall-clock limit of the test entry point, default 1200 s. When the real-time factor is below 0.5, the mission may be stopped before 600 simulation seconds; in that case `harness_timeout_or_launcher_exit` appears in `test_result.json` |

**Running notes:**

- Run only one at a time. Before starting, make sure no Gazebo/ROS processes are left over.
- When running a batch, C first confirms that `systemd-timesyncd` is not running and monitors the system clock alongside. If a jump-back occurs, the run is aborted and the record kept.
- Keep failed runs too; do not replace them with reruns.
- **After each run, check it with the version 4 freeze check script.** It checks source, parameters and run options. Runs with a `FAIL` result are kept separately, and which batch they belong to is decided after investigation. [Version 4 freeze notes](../c_freeze_20261203_v4/README.md)
- **Suggestion (C's suggestion, not a settled rule):** for the same scene, alternate Baseline, Proposed, Baseline, Proposed, so that one strategy's runs are not concentrated in the same period.

**`status` in `test_result.json`:**

- With `--motion-validation`, a run is `passed` when both of the following hold:
  - the final standstill has been verified;
  - the end reason is one of "all registered", "budget reached" or "exploration exhausted".
- **blocked's observable upper limit is 5/6, and every run uses the full 600 s simulation budget.** The barrier `blocked_north_branch` at world coordinates (0, 4.05) m is 2.56 m wide and 0.9 m high and hides `loop_sign_valve_02` in the north branch. None of the existing 16 blocked runs by C and D (including the two version 4 runs) detected this sign. Reaching the budget with a final standstill counts as `passed`.
- **When comparing blocked, look at registration counts and per-sign confirmation times.** `first_confirmed_at` in `targets.json` is the confirmation time of the evidence finally used. For cross-run comparisons of elapsed time, subtract that run's `summary.json.start_sim_time`. `far_fallback` records keep the original far confirmation time. Total time is determined by the 600 s budget and is not used to compare the two strategies.
- All other end reasons are `failed`; please send the materials to C as described in section 6.

## 2. Differences between Baseline and Proposed

| | Baseline | Proposed |
|---|---|---|
| Frontier selection and scoring | Same | Same |
| Navigation, rotation sweep, laser cleanup, camera wall re-look, failed-sign revisit | Same | Same |
| Sign confirmation, registration, fault recovery, SLAM jump guard | Same | Same |
| **On the way to an ordinary frontier** | **Always keeps the original goal** until it is reached, fails or times out | When all conditions in section 3 are met, **may switch to another ordinary frontier** |

**What switching actually looked like in the existing pilots (simulation, seeds not controlled, cannot be used to judge which is better):**

- **branch:** none of the 4 Proposed runs switched. In the pilots with 2 runs of each strategy, there were 334 moments where "the goal had been held for a full 5 s and the current goal's gain V was below the threshold", all less than 2 m from the goal (at most about 1.3 m), and all were blocked by the distance guard. So on branch, both strategies actually performed the same actions, and differences in results only reflect random variation between runs.
- **loop, blocked:** 9 of 11 Proposed runs (10 loop, 1 blocked) switched once each. Of these, 4 reached the new goal, 4 were interrupted on the way by a new sign (normal behaviour), and 1 had a Nav2 error 103.

## 3. Goal-switch rules (Proposed only)

Listed in code execution order; if an earlier step is not satisfied, the next step is never reached.

| Stage | # | Condition (all must hold to continue) | Parameter | Recorded when not satisfied? |
|---|---|---|---|---|
| **A. State machine calls the strategy** | 1 | In `EXPLORE / NAVIGATING`, not waiting for a cancellation | — | No |
| | 2 | At least 5 s since the goal was sent, at least 1 s since the last reassessment | `core.minimum_hold_s` = 5 s<br>`core.reassess_interval_s` = 1 s | No |
| **B. Start computing a replacement goal** | 3 | The current goal is an ordinary frontier, not a cleanup, revisit or wall re-look | — | No |
| | 4 | The current goal was not obtained by the previous switch (no consecutive switches) | — | No |
| | 5 | The number of effective switches in this run is below the limit | `proposed.max_switches` = 3 | No |
| | 6 | The straight-line distance from the robot to the current goal is ≥ 2 m | `proposed.min_goal_distance_m` = 2.0 m | **No** |
| | 7 | The current goal's V (unknown area still visible within 1.5 m of the goal) is below the threshold | `proposed.threshold_m2` = 0.25 m² | No |
| | 8 | No computation running in the background; at least 5 s since the last failure, and the map has been updated | `proposed.retry_interval_s` = 5 s | Counted in `proposed_throttled_by_reason` |
| **C. Find a replacement goal** | 9 | V recomputed on the same map snapshot is still below the threshold | 0.25 m² | `current_gain_at_or_above_threshold` |
| | 10 | By shared score from high to low, take the first qualifying candidate: ordinary frontier, reachable on the safe grid, ≥ 0.65 m from the old goal, expected gain ≥ 0.25 m² | `frontier.visit_radius` = 0.65 m | `no_eligible_frontier` |
| **D. Final judgement** | 11 | The computed result still corresponds to the same goal and the same navigation token | — | `goal_changed` / `nav_token_changed` |
| | 12 | The result is fresh enough: the map is at most 3 maps behind and the result is no older than 3 s | `proposed.max_map_lag` = 3<br>`proposed.result_ttl_s` = 3 s | `map_lag` / `expired` |
| | 13 | Rechecking steps 3–6 at this moment, they still hold | Same as above | `near_goal` etc. |
| **E. Execute the switch** | 14 | Cancel the old goal; the new goal is sent only after cancellation is acknowledged and standstill verified, and only then does it count as 1 effective switch | — | `switch_applied` |
| | 15 | The abandoned old goal cools down for 30 s and does not count as a failed visit | `frontier.cooldown_s` = 30 s | — |

- The results of steps 9–14 are counted in `proposed_alternatives_by_reason` in `summary.json`.
- **Nothing is recorded when steps 1–7 are not satisfied.** So if all switch-related statistics in the summary are 0, that does not mean anything is broken; this is usually the case on branch. To know which step blocked it, C needs to reconstruct it from the logs with `05_validation/results/pilot_20261130/analyse_pilot.py` (the required files are in section 6).

## 4. Stop rules

### 4.1 When the mission ends

Timing starts at the moment "sensors are healthy, all Nav2 lifecycle nodes are ACTIVE, and the action servers are ready"; the time spent waiting for startup does not count towards the 600 s budget.

| `termination_reason` | Condition | `completed` | `status` |
|---|---|---|---|
| `all_required_ids_registered` | During the mission, all required slots have received registration receipts, and there are no pending provisional results | true | passed |
| `time_budget` | The full 600 simulation seconds are used | false | passed |
| `exploration_exhausted_incomplete` | Available frontiers, cleanups, revisits and wall re-looks are exhausted, and the selector, still rechecking every 2 s under the original rules, finds no new goal 3 times in a row | false | passed |
| `persistent_stagnation` | No progress for 120 s in a row. Progress means: reaching a navigation goal, completing a rotation sweep, a registration being accepted. Since 12-03 (version 3), time stopped for signs (waiting to settle, turning, confirming) does not count towards these 120 s, and `summary.json` records this time as `sign_stop_s` | false | failed |
| `recovery_limit` | Entering fault recovery for the 4th time (at most 3 per run) | false | failed |
| `recovery_timeout` | A recovery is still not finished after 20 s | false | failed |
| `unrecoverable_cancel_failure` | Cancellation fails or times out during recovery | false | failed |
| `registration_ack_timeout` | No receipt within 5 s after submitting a registration | false | failed |
| `unrecoverable_fault` | Fatal events: simulation clock going backwards, background computation error, unknown action state, operator interrupt (Ctrl-C), etc. | false | failed |
| `strategy_exception`, `invalid_strategy_decision` | Error in strategy code | false | failed |
| `startup_not_ready` | Inputs or Nav2 still not ready within 90 s of launch; the mission never started | false | failed |
| `final_stop_unverified` | Ended for any of the above reasons, but the final standstill could not be verified | false | failed |

- `core_termination_reason` in `summary.json` keeps the original reason given by the state machine; `termination_reason` differs from it only when the final standstill was not verified.
- `completed` being true requires all registration receipts to be collected during the run and standstill to be verified at the end. Provisional entries do not count as registrations. For any end reason, the verdict is first made under the original rules, then the remaining far evidence is submitted as fallback registrations, and finally `targets.json` and `summary.json` are written. So when a fallback registration fills the last slot, the final registration count can meet the target while the mission still keeps the actual reason, such as budget reached or exploration exhausted.
- Active revisits and waiting for near evidence may make a run take longer. Only sign stops (waiting to settle, turning, confirming) are deducted from the 120 s stagnation timer; driving time to revisit points still counts.

### 4.2 Stopping motion (the standstill barrier)

- C's node **does not publish `/cmd_vel`**; all motion is done through Nav2 actions.
- Each time it needs to stop, it first sends STOP and cancels the current action. The next action starts only when both of the following hold:
  1. the action has reached a terminal state;
  2. fresh odometry shows linear velocity < 0.02 m/s and angular velocity < 0.05 rad/s continuously for 1 s, with a sampling interval of no more than 0.25 s and data no older than 1 s.
- Cancellation must be acknowledged within 5 s; otherwise fault recovery is entered. If already in recovery, the mission ends directly.
- Situations that trigger a stop: seeing a candidate sign, Proposed switching goals, navigation timeout, sweep timeout, entering fault recovery, a SLAM jump while confirming a sign, and mission end.

### 4.3 Order of handling when multiple events occur together

From high to low: budget exhausted or fatal error > SLAM jump > sensor/TF stale > registration result > new candidate sign > action result > strategy reassessment (goal switch).

## 5. Recovery and failure handling

### 5.1 Entering fault recovery `HALT_RECOVER` (uses a recovery count; at most 3 per run)

**Triggers:**

- Sensor or TF stale: laser > 2 s, odometry > 1 s, TF > 2 s, camera > 2 s, map > 10 s, or wheel odometry reporting ERROR;
- Cancellation not acknowledged within 5 s;
- No reply from the selector within 10 s.

**Process:** stop and cancel the action → wait until cancellation is acknowledged **and** sensors are healthy again → must finish within 20 s → continue from where it was interrupted:

| What it was doing when interrupted | After recovery |
|---|---|
| Navigating | First check whether the old goal is still valid (within 5 s). If valid, continue to it; otherwise select a new goal |
| Rotation sweep | Sweep again at the original viewpoint |
| Confirming a sign | This confirmation counts as 1 failure, then exploration continues |
| Turning towards a sign (confirmation not yet started) | No failure counted; exploration continues |
| Selecting a goal | Select again |
| Localisation hold after a SLAM jump | Return to localisation hold |

If staleness occurs again during recovery, the recovery count does not increase and it keeps waiting.

### 5.2 No recovery, no count used, select a new goal directly

| Situation | Handling |
|---|---|
| Navigation failure (Nav2 rejects or aborts, including error codes 102, 103) | Select a new goal directly; the failed goal cools down for 30 s |
| Navigation timeout (60 s) | Cancel and come to a standstill first, then select a new goal |
| Rotation sweep rejected or aborted (e.g. error code 703, collision ahead) | Select a new goal directly, without repeating the rotation at the same viewpoint |
| Rotation sweep timeout (20 s) | Cancel and come to a standstill first, then select a new goal |
| Initial turn of a wall re-look fails or times out | Abandon this wall viewpoint |

These situations are still bounded by the 120 s stagnation limit and the 600 s budget.

### 5.3 SLAM jump guard (does not use a recovery count)

- **Detection:** `map→odom` translates ≥ 0.5 m or rotates ≥ 5° within 2 s.
- **While turning towards or confirming a sign:** abort this confirmation without counting a failure; stop and enter `LOCALIZATION_HOLD`.
- **While navigating or sweeping:** the current action is not interrupted, but no new candidate signs are accepted until localisation settles.
- **Settling:** changes < 0.05 m and < 1° for 3 s in a row; after 15 s, the value at that moment is taken. Then the positions of existing signs are corrected with the measured transform, and the mission continues.
- **Records:** `localization_jump_count`, `localization_suspect`, `registrations_crossing_jumps` in `summary.json`.

### 5.4 Sign confirmation and retries

1. **Candidates and gates.** When a confirmation window starts, candidates are classified by the horizontal distance from the robot base to the candidate sign: ≤2.5 m is near, >2.5 m is far. Candidates where the camera's line of sight deviates more than 60° from the sign face normal are queued for revisit without using an attempt. Signs already registered, awaiting a registration receipt or in cooldown are handled as before.
2. **Standstill and evidence.** After coming to a standstill, the robot turns towards the sign. The turn is skipped when the deviation is below 8°, and a 5° rotation (Spin) overshoot is compensated when turning. Within the same 10 s confirmation window, at least 3 valid images with different timestamps must have pairwise 3D position differences below 0.3 m. After standstill, the distance is re-evaluated from the pose at that moment: if a sign triggered as near is already beyond 2.5 m at standstill, and the far attempts are used up or a provisional entry exists, this confirmation is abandoned without using an attempt and the original task resumes (transition reason `confirmation_range_unavailable`). Version 3 counted this case as one near attempt; version 4 changed it to guarantee that all near registrations are within 2.5 m.
3. **Far stored as provisional, near first.** Each sign has a budget of 4 near and 4 far attempts. Only failures use far attempts. On the first successful far confirmation, the position, original confirmation time and image evidence are kept, later far candidates of that sign are skipped, and the remaining near attempts are kept. A successful near confirmation submits a normal registration (5 s receipt limit), and the provisional result is discarded once the registration is accepted. Existing far evidence is kept even after the near attempts are exhausted.
4. **Failures and revisits.** One retry with an 8° offset is allowed at the same stopping point. After that, the same sign can trigger again only at least 2 s after the last failure and after the robot has moved at least 0.2 m. Ordinary frontiers and laser cleanup come first, then revisits, and wall re-looks last. Provisional signs are also actively revisited, preferring square-on to the sign face (0°, ±20°, ±40° relative to the normal, about 1.3 m or 1.6 m). All candidate revisit points for provisional signs are within 2.25 m, leaving margin for navigation (Nav2)'s 0.25 m arrival tolerance. If no near point is reachable, the provisional entry is kept. Only ordinary failed signs without a provisional entry use version 3's further fallback points. On arriving at a revisit point, the 60° incidence angle is also checked, and confirmation does not start if it is exceeded (`revisit_arrival` in `adapter.jsonl`, reason `sign_too_oblique`); version 3 did not check the angle on arrival at the revisit point.
5. **End and logs.** See §4.1. Both strategies use the same rules; `sign_stop_s` still accumulates the simulation seconds spent waiting to settle, turning towards signs and confirming.

| Log | Version 4 fields and how to read them |
|---|---|
| `targets.json` | `confirm_source` of each record is `near` or `far_fallback`, and `confirm_distance_m` is the horizontal distance (m) when the confirmation window started. `first_confirmed_at` and the image references correspond to the confirmation window finally used. |
| `summary.json` | `provisional_count` and `provisional_ids` count the signs ever stored as provisional in this run, including those later replaced by near registrations. `far_fallback_count` and `far_fallback_ids` count only registrations that actually used fallback evidence. |
| `nav_goals.jsonl` | `provisional_stored`, `provisional_discarded` and `far_fallback_registered` correspond to provisional storage, discarding after a near result is accepted, and fallback registration at the end. |
| `transitions.jsonl` | `STORE_PROVISIONAL`, `DISCARD_PROVISIONAL` and `SUBMIT_REGISTRATION` with `confirm_source=far_fallback` can be seen in the `actions` of state transitions. |
| `START_CONFIRM` | The existing `attempt` means the number of near attempts used; before any near confirmation, a far window shows 0. To identify far confirmations and read the corresponding far count of the window, look at `far` and `far_attempts`. |

## 6. Materials to send to C when something goes wrong

**What to send:** the whole `results/<run_id>/` directory plus the `<log-root>/<run_id>/` directory. If the latter is too large, `images/` can be left out at first; the `slam_inputs/` bag is needed for SLAM-related problems. Also attach the console output.

| Symptom | Where to look first |
|---|---|
| `status` is `failed` | `termination_reason`, `core_termination_reason`, `recoveries`, `sweeps_failed` in `summary.json`; `transitions.jsonl` |
| Proposed never switches | The `proposed_*` fields in `summary.json`. If all are 0, see the notes in section 3; C reconstructs the reason with `analyse_pilot.py`, which needs `results/<run_id>/` and `<log-root>/<run_id>/b_telemetry/` |
| Registration count is full, but few scoring matches | `targets.csv`, `targets.json`; `localization_jump_count`, `registrations_crossing_jumps`; the bag |
| Robot stays still for a long time or spins in place | `nav_goals.jsonl`, `adapter.jsonl`, `events.jsonl` |
| Clock jump-back | `unrecoverable_fault` with the error `simulation_clock_reversed_restart_required`; also check the clock monitoring records |
| Mission stopped before 600 simulation seconds | `harness_timeout_or_launcher_exit`, `elapsed_wall_s`, `launcher_exit` in `test_result.json`. When the test entry point stops the mission, the end reason shows as `unrecoverable_fault` (operator interrupt) |

**Known behaviour, not anomalies:**

- Gazebo exits with −11 when it receives SIGINT after standstill;
- The planner's `worldToMap failed` and the controller's `Failed to make progress` appear in the logs;
- Every blocked run reaches the budget;
- Proposed does not switch on branch.

## 7. Full parameter table (values actually in effect in the pinned version)

- **Source:** [mission.yaml](../../../03_src/ros/g13_mission/config/mission.yaml) plus code defaults.
- **Where recorded.** `parameters` in `results/<run_id>/run_context.json` saves the values actually loaded. Version 4 keeps version 3's parameter set: Baseline has 106 items and Proposed 112, of which 100 are fixed and shared, 6 are checked per run, and another 6 are Proposed-only.
- **The current frozen version is `4749fd1` (version 4).** [How to check each run](../c_freeze_20261203_v4/README.md)

| Category | Parameter | Value |
|---|---|---|
| Mission | `core.mission_budget_s` | 600 s |
| | `core.navigation_timeout_s` / `core.sweep_timeout_s` / `core.turn_timeout_s` | 60 s / 20 s / 12 s |
| | `core.confirmation_timeout_s` / `core.confirmation_retries` | 10 s / 1 |
| | `core.cancel_timeout_s` / `core.selection_timeout_s` / `core.registration_timeout_s` / `core.goal_validation_timeout_s` | 5 s / 10 s / 5 s / 5 s |
| | `core.recovery_limit` / `core.recovery_timeout_s` | 3 / 20 s |
| | `core.stagnation_timeout_s` | 120 s |
| | `core.no_goal_rechecks` / `core.no_goal_recheck_interval_s` | 3 / 2 s |
| | `core.minimum_hold_s` / `core.reassess_interval_s` | 5 s / 1 s |
| Proposed | `proposed.threshold_m2` | 0.25 m² |
| | `proposed.min_goal_distance_m` | 2.0 m |
| | `proposed.max_switches` | 3 |
| | `proposed.result_ttl_s` / `proposed.max_map_lag` / `proposed.retry_interval_s` | 3 s / 3 maps / 5 s |
| Signs | `min_valid_detections` / `confirmation_spread_m` | 3 frames / 0.3 m |
| | `association_radius_m` / `association_hold_s` | 0.5 m / 2 s |
| | `sign.max_attempts` / `sign.cooldown_s` / `sign.movement_m` | 4 / 2 s / 0.2 m |
| | `sign.max_confirm_range_m` / `sign.max_confirm_incidence_deg` (tiered by horizontal distance at confirmation start, filtered by incidence angle) | 2.5 m / 60° |
| | `sign.max_far_attempts` (kept in version 4; far failures counted separately, first success stored as provisional) | 4 |
| | `sign.turn_threshold_deg` / `sign.retry_offset_deg` / `motion.spin_overshoot_deg` | 8° / 8° / 5° |
| Health and standstill | `scan_stale_s` / `odom_stale_s` / `tf_stale_s` / `camera_stale_s` / `map_stale_s` | 2 / 1 / 2 / 2 / 10 s |
| | `stop_dwell_s` / `stop_max_gap_s` | 1 s / 0.25 s (thresholds 0.02 m/s, 0.05 rad/s) |
| | `startup_timeout_s` | 90 s |
| Frontier | `frontier.clearance` / `frontier.gain_radius` / `frontier.minimum_gain_m2` | 0.23 m / 1.5 m / 0.12 m² |
| | `frontier.visit_radius` / `frontier.cooldown_s` | 0.65 m / 30 s |
| Wall re-look | `wall.enabled` / `wall.max_viewpoints` / `wall.min_gain_m` | true / 40 / 0.4 m |
| SLAM jump | `slam.guard_enabled` | true |
| | `slam.jump_window_s` / `slam.jump_translation_m` / `slam.jump_yaw_deg` | 2 s / 0.5 m / 5° |
| | `slam.settle_s` / `slam.settle_translation_m` / `slam.settle_yaw_deg` / `slam.settle_timeout_s` | 3 s / 0.05 m / 1° / 15 s |

## 8. Evaluation rules (confirmed by the group on 2026-12-03, frozen during the formal experiments)

### 8.1 How to report the primary result

- The primary results table shows three items side by side:
  1. the number of matches with position error ≤ **10 cm** (the main threshold);
  2. the number of matches with position error ≤ **25 cm**;
  3. the **runtime registration count**, i.e. the number of `registered_ids` in `summary.json`, in its own column.
- In the report, items 1 and 2 are written as "the number meeting both class and position requirements"; **they must not be stated directly as how many signs were found**.
- Unmatched registrations are also kept and listed; in the scoring results they correspond to `unmatched_prediction_ids`.
- In B's scorer, these two tolerances are also the matching thresholds: registrations beyond the tolerance count as false positives, and the corresponding ground-truth signs count as false negatives. Distances are computed in 3D.

### 8.2 What is frozen

The following are frozen together and are identical for both strategies:

| Item | Frozen value |
|---|---|
| Scorer | `scripts/evaluate_targets.py` of B `60116ee` (the core is `g13_localization/evaluation.py`) |
| Matching mode | `class_position`: same class, one-to-one, first maximise the number of matches, then minimise the total distance |
| Tolerance | 0.10 m (primary) and 0.25 m (alongside), with the scorer run once for each |
| Alignment file | `world_from_map` is fixed by the spawn pose and TF: x = −2.0 for branch, x = −4.5 for loop / blocked; y = 0, yaw = 0, z = 0.01. **It is not fitted to detection results, and no offset is added** |
| Ground-truth reference point | Sign-face centre, see 8.3 |
| blocked denominator | 6 signs; the 5 observable signs are also counted separately |

- The alignment file is produced and verified by the evaluators.
- C's current code commit is `4749fd1`; mission parameters, run options and the per-run check script are in the [version 4 freeze manifest](../c_freeze_20261203_v4/README.md). Historical runs form separate batches according to their own code. [Version 1 `ab5b10d`](../c_freeze_20261203/README.md) · [Version 2 `df89566`](../c_freeze_20261203_v2/README.md) · [Version 3 `25c3d6f`](../c_freeze_20261203_v3/README.md)
- Suggestion (C's suggestion): when freezing, record the SHA256 of the alignment file and of the transformed ground-truth file, and cite both hashes in every run's scoring result.
- If the code must be changed during the formal experiments, record before and after in separate batches and do not mix them in statistics.

### 8.3 Ground-truth reference point

- `position` in the original JSON is the sign model's origin, i.e. the centre of the board. The sign face is half the board thickness (0.02 m / 2 = 1 cm) forward along its orientation.
- The evaluation uniformly uses the sign-face centre: this 1 cm is converted using the model's `yaw`, generating a new ground-truth file. **The original JSON is kept unchanged.**
- **The ground-truth file for blocked must be `underground_loop_signs.json`.** The `underground_blocked.json` mentioned in D's instructions only records the three added obstacles and has no signs; giving it to the scorer causes an immediate error. I checked that the positions and orientations of the 6 signs in the blocked world file are exactly the same as in `underground_loop_signs.json`.

The sign-face centres C computed independently from the world files (world coordinates, in m) are as follows, for cross-checking against the ground-truth file the evaluators produce:

| Scene | Sign | Sign-face centre (x, y, z) |
|---|---|---|
| branch | `sign_electric` | (3.390, 0.000, 0.34) |
| branch | `sign_valve` | (0.090, 2.300, 0.34) |
| branch | `sign_exit` | (−3.390, 0.000, 0.34) |
| loop / blocked | `loop_sign_exit_00` | (−5.890, 0.000, 0.34) |
| loop / blocked | `loop_sign_exit_01` | (−4.000, −3.390, 0.34) |
| loop / blocked | `loop_sign_valve_02` | (0.000, 5.090, 0.34) |
| loop / blocked | `loop_sign_valve_03` | (−0.400, 1.610, 0.34) |
| loop / blocked | `loop_sign_electric_04` | (2.500, −4.890, 0.34) |
| loop / blocked | `loop_sign_electric_05` | (5.890, 0.000, 0.34) |

### 8.4 Historical rough calculation: only to show the sensitivity of the threshold

- **Method:** use the spawn point for a temporary alignment and compute the 3D distance to the nearest ground-truth sign of the same class; this is not one-to-one matching, and the ground truth was not converted to the sign face. The 2 runs known to have SLAM jumps are excluded. Most runs used the old detector.
- **Results:**
  - 115 registrations across all 28 runs: median error 3.8 cm, maximum 22.3 cm; 83% within 10 cm, 100% within 25 cm.
  - Of these, 36 registrations across the 9 runs using S1 SLAM: 86% within 10 cm, 100% within 25 cm.
- Registrations falling between 10 and 25 cm are almost all on loop, mostly ELECTRIC.
- **These numbers do not enter the formal results.** The formal results are recomputed with the unified one-to-one scoring of 8.2.

### 8.5 The six version 4 reference runs

Version 4 was motivated by the combined 188 registrations of C's local runs and D's runs with `ab5b10d`. 93% of registrations with a distance ≤2.5 m at confirmation start met 10 cm (median error 0.03 m), while the 2.5–3.5 m, 3.5–4.5 m and >4.5 m groups reached 39%, 30% and 22%. Far evidence still met the 25 cm tolerance in 78%–100% of cases. In D's six blocked runs, `loop_sign_electric_04` could only be seen from far away in about four runs.

The six version 3 runs reached 17/28 at ≤10 cm and 26/28 at ≤25 cm, and 10 of the 11 registrations beyond the 10 cm tolerance came from far away. The four version 2 runs reached 16/17 at ≤10 cm. The denominators are the registration counts of the corresponding batches. The per-run table and time metrics of the six version 4 runs are in the [version 4 freeze notes](../c_freeze_20261203_v4/README.md).

| Batch (1 run per condition) | branch + loop (4 runs): registered / ≤10 cm / ≤25 cm | branch + loop times (s) | blocked (2 runs): registered / ≤10 cm / ≤25 cm | Total: registered / ≤10 cm / ≤25 cm |
|---|---|---|---|---|
| Version 2 `final_*` (`df89566`, never confirms from far) | 17 / 16 / 17 | 267, 175, 601 (budget reached), 547 | Not run by C | 17 / 16 / 17 |
| Version 3 `v3f_*` (`25c3d6f`, far success registers immediately) | 18 / 12 / 16 | 95, 145, 446, 322 | 10 / 5 / 10 | 28 / 17 / 26 |
| Version 4 `v4_*` (`4749fd1`, far only as fallback) | 18 / 16 / 18 | 152, 136, 440, 370 | 9 / 6 / 8 | 27 / 22 / 26 |

Times are, in order, branch Baseline, branch Proposed, loop Baseline, loop Proposed. The three versions differ in scene composition and number of runs, each condition has only 1 run, and routes vary widely, so this table only shows trends and cannot be taken as a statistical conclusion on which strategy or version is better.
