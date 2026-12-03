# Group 13 – Part C: Exploration and Mission Control

**Owner:** Yutian Wu (member C) · **Branch:** `features/C_mission_planning` · **Last updated:** 3 December 2026

> **Scope of the evidence.** Every result in this branch comes from Gazebo simulation
> (ROS 2 Jazzy on Windows 11 + WSL2). Most configurations have one or two runs with
> uncontrolled seeds. The group froze the Proposed parameters on 3 December.
> Each freeze has its own run batch, including failed runs.

## Contents

1. [What part C is responsible for](#1-what-part-c-is-responsible-for)
2. [Status at a glance](#2-status-at-a-glance)
3. [How C fits into the team system](#3-how-c-fits-into-the-team-system)
4. [What I built](#4-what-i-built)
5. [Results (simulation)](#5-results-simulation)
6. [How to build and run](#6-how-to-build-and-run)
7. [Open items and known limitations](#7-open-items-and-known-limitations)
8. [Development timeline](#8-development-timeline)
9. [Repository map](#9-repository-map)
10. [Record-keeping conventions](#10-record-keeping-conventions)

---

## 1. What part C is responsible for

From the group proposal ([00_reference/Group_13_Proposal.docx](00_reference/Group_13_Proposal.docx)), C owns:

- frontier extraction and goal selection on the online SLAM map;
- the two exploration strategies compared in the project, **Baseline** and **Proposed**;
- sign confirmation: pause exploration, confirm a sign from several images, then resume;
- the target register: de-duplication, export and the run-time completion check;
- termination conditions, recovery from stale scan/camera/TF, and confirmation retries and cooldowns;
- C's own code, configuration, validation and report chapter, plus taking part in the paired experiments and a peer review.

Team boundaries ([02_interfaces/interface_contract.md](02_interfaces/interface_contract.md)):

- **A:** vision, meaning sign detection and the sign's pose relative to the camera.
- **B:** odometry, SLAM/TF, mapping detections into map coordinates, and the offline scorer.
- **D:** simulation launch, logging and metric aggregation.

## 2. Status at a glance

| Part | Status | Where |
|---|---|---|
| Frontier exploration, shared by both strategies | Done. 100 % reachable-area coverage in the final simulation run on each of the four layouts | [03_src/frontiers](03_src/frontiers), §5.2 |
| Mission state machine (pure Python, no ROS) | Done. 138 unit tests | [03_src/mission_control](03_src/mission_control) |
| Target register and sign identity | Done. `trust_id` and `class_position` modes | [03_src/target_register](03_src/target_register), [support.py](03_src/ros/g13_mission/g13_mission/support.py) |
| ROS 2 mission node `g13_mission` | Done. Runs inside B's launcher with A's detector | [03_src/ros/g13_mission](03_src/ros/g13_mission), §5.3 |
| Sign-approach motion, camera wall view, revisits | Done | §4.1, §4.2, §5.5 |
| Baseline strategy | Done | [strategies.py](03_src/mission_control/strategies.py) |
| Proposed strategy | Implemented and piloted. Parameters frozen on 3 December | [proposed.py](03_src/ros/g13_mission/g13_mission/proposed.py), §4.3, §5.6 |
| SLAM jump guard | Implemented | [slam_jump.py](03_src/ros/g13_mission/g13_mission/slam_jump.py), [localization_guard.py](03_src/ros/g13_mission/g13_mission/localization_guard.py) |
| Frozen parameter set | Done. Fourth freeze at `4749fd1` (3 Dec) | [c_freeze_20261203_v4](05_validation/results/c_freeze_20261203_v4/README_CN.md) |
| Formal paired experiments | **Not started** (D runs the batch with the fourth freeze) | §7 |
| Report chapter and peer review | **Not started** | [07_report/outline.md](07_report/outline.md), [08_handover/checklist.md](08_handover/checklist.md) |

## 3. How C fits into the team system

```mermaid
flowchart LR
    A["A: sign detector<br/>(camera images)"] -->|detections| BM["B: target_mapper<br/>(map coordinates)"]
    BM -->|MappedObservation| N
    BS["B: slam_toolbox + wheel odometry"] -->|map, TF, scan, odom| N
    subgraph C["C: g13_mission node"]
        N["ROS adapter<br/>(single dispatch thread, sim time)"] --> M["MissionMachine<br/>(pure Python core)"]
        M --> S["Strategy<br/>Baseline / Proposed"]
        N --> F["FrontierSelector<br/>+ laser cleanup + wall view"]
        N --> R["TargetRegister<br/>+ sign association"]
    end
    N -->|"NavigateToPose, ComputePathToPose,<br/>Spin, cancel"| NAV["Nav2"]
    N -->|"targets.csv, summary.json, logs"| OUT[("results/run_id/")]
```

At run time the mission never reads ground truth. Truth from the scene files is used only after
a run, to score coverage, map quality and sign positions.

## 4. What I built

### 4.1 Frontier exploration: [03_src/frontiers](03_src/frontiers)

- **Frontiers.** Free cells (values 0–20) that are 4-adjacent to unknown cells. Frontiers closer than 0.23 m to a wall are dropped; the rest are grouped into 8-connected clusters of at least 3 cells.
- **Approach points.** Up to 12 per cluster, about 0.65 m apart, in the safe free region connected to the robot, and at least 0.65 m from the robot.
- **Score.** `unknown area visible / (1 + 0.5 × path length) / (1 + 3 × nearby visits)`. The visible unknown area is estimated with 72 rays within 1.5 m, stopped by known obstacles. The minimum useful area is 0.12 m².
- **Visit memory.** Visits are stored in map coordinates. Two low-gain visits block a place until at least 0.20 m² of new map evidence appears there; the memory does not simply expire with time.
- **Laser cleanup.** When frontiers run out, the robot looks at leftover wall-adjacent unknown cells from safe free space with 0.35 m clearance, nearest first. Limits: 6 cleanups, 2 without gain, 2 "on the way", 4 m maximum path for a low-gain cleanup and 10 m in total.
- **Path check.** Every goal is re-checked with Nav2 `ComputePathToPose` before it is sent.
- **Camera wall view** ([wall_view.py](03_src/frontiers/wall_view.py), 29 Nov). After laser exploration, the robot visits viewpoints that let the camera see wall faces it has not seen yet, because signs hang on walls.
  - A wall counts as seen at camera depth 1.0–1.4 m, within ±18°, at ≤50° incidence and with line of sight.
  - Viewpoints are ranked by new wall length / (1 + 0.5 × path). Each must add at least 0.4 m of wall.
  - Limits: 2 attempts per wall segment and 40 viewpoints per run. The robot sweeps a +40° arc on arrival.
  - Switch: `wall.enabled`. This goes beyond the proposal's method.
- **Revisit** ([revisit.py](03_src/frontiers/revisit.py)). Failed confirmations and signs with provisional far evidence enter the revisit queue. The robot first tries a different viewpoint in front of the board.
  - Since 3 Dec the revisit goes in front of the board first. A line fitted to the mapped wall within 0.35 m of the sign gives the board's facing direction. Viewpoints lie 0°, ±20° or ±40° off that direction, about 1.3 m or 1.6 m from the sign, reachable and with line of sight; square-on comes first.
  - Reason: in loop runs (29 Nov–1 Dec) one ELECTRIC board failed every confirmation at 1.4–1.8 m and a 73–76° angle to the board. The old revisit moved along the same sightline, so the angle did not change.
  - If no single wall line is found (a corner, clutter or no mapped wall), the old sightline move and then the original pose are used.
  - For provisional signs every goal lies within 2.25 m of the sign, allowing for Nav2's 0.25 m arrival tolerance. If all such poses are unreachable, the far evidence remains available at mission end. After an ordinary failure without provisional evidence, a farther viewpoint can still be tried if the near poses are unreachable.

### 4.2 Mission state machine: [03_src/mission_control](03_src/mission_control)

- **Deterministic core.** One event in, a new state plus a list of actions out. It has no ROS, no file access and no system clock: time arrives with each event, so tests are repeatable. The full transition table is in [mission_control/README.md](03_src/mission_control/README.md) (Chinese).
- **States.** `INIT`, `EXPLORE` (`SELECTING` / `NAVIGATING` / `WAIT_CANCEL`), `VIEWPOINT_SWEEP`, `TURNING`, `CONFIRM`, `LOCALIZATION_HOLD`, `RESUME`, `HALT_RECOVER`, `COMPLETED`, `TERMINATED`.
- **Simultaneous events** are processed by priority, highest first:
  1. budget exhausted or fatal error;
  2. stale sensor or TF;
  3. all required signs registered;
  4. new sign candidate;
  5. action results;
  6. strategy re-assessment.
- **Cancel barrier.** A new action starts only after the old one is cancelled *and* the robot is verified to have stopped.
- **Navigation failures and timeouts** select a new goal directly; they do not use recovery attempts. **Refused or aborted sweeps**, such as Nav2 Spin error 703 (collision ahead), also select a new goal instead of retrying the same viewpoint.
- **Confirmation failures** do not use recovery attempts. One 8° offset retry is available at the same stop. A new detection trigger after failure needs at least 2 s and 0.2 m of robot movement.
- **Confirmation range in v4.** The horizontal distance from the robot base to the mapped sign at the start of confirmation sets the range band. At ≤2.5 m a successful confirmation submits the near evidence for registration. Above 2.5 m a success stores the position and evidence under the sign's ID and queues a near revisit. It uses no near attempt. Further far confirmations of that sign are suppressed. An accepted near registration discards its provisional result.
  - A stored result does not satisfy the mission inventory. On every terminal path the remaining stored results are submitted as far fallbacks before the result files are written. The original end reason and completion decision are retained. Confirming the last visible signs from afar can therefore lengthen a run.
  - The range is checked again once the robot has stopped, because braking or turning can carry a near trigger past 2.5 m. If the sign then has no far attempt left, or already has provisional evidence, the confirmation is dropped without using an attempt and the mission resumes. V3 counted such a start as a near attempt. This keeps every near registration within 2.5 m. Transition reason: `confirmation_range_unavailable`.
  - Six reference runs of v4 (one per scene and strategy, 3 Dec): 22 of 27 registrations within 10 cm and 26 within 25 cm, against 17/28 and 26/28 for v3. All 10 provisional results were later replaced by near registrations, so no far fallback was used. [Freeze and run details](05_validation/results/c_freeze_20261203_v4/README_CN.md)
  - Each sign has four near attempts and a separate budget of four far failures. V4 uses the existing range, incidence and retry parameters. Across 188 historical registrations the 10 cm match rates were 93% at ≤2.5 m, 39% at 2.5–3.5 m, 30% at 3.5–4.5 m and 22% beyond 4.5 m.
  - Reason: in D's two branch runs of 3 Dec, the ELECTRIC board at the end of the corridor was seen head-on from 4.1–5.4 m. All 4 attempts were used there within the first 131 s, with no detection while stopped. Later, 292 and 94 detections from within 2.5 m were refused by the attempt limit, and the board was never registered.
  - Version 2 (`df89566`) refused far confirmations. In four of D's six blocked runs (`ab5b10d`), one ELECTRIC board was only seen from 3.9–4.8 m. Across the six runs 10 of 23 far starts succeeded. One board succeeded on its fourth far attempt.
  - Over the local runs up to 3 Dec, confirmations started 2.5 m or more away succeeded in 7 of 34.
- **Confirmation angle** (since 3 Dec, `sign.max_confirm_incidence_deg` = 60°). The board's facing direction comes from the mapped wall behind it (the same line fit as the revisit). A candidate seen more than 60° off that direction does not stop the robot and uses no attempt. The sign is instead queued for a square-on revisit, like a failed sign. Without a single wall line there is no angle check.
  - Since v4 the same 60° check also applies when the robot arrives at a revisit pose, for failed and provisional signs alike. V3 skipped it there. A refused arrival is logged as `revisit_arrival` with reason `sign_too_oblique`.
  - Reason: with the camera within 2.5 m, confirmations started more than 60° off the board succeeded in 4 of 30, against 137 of 185 at 60° or less (local and D runs up to 3 Dec).
  - Offline replay on those runs' final maps: the map-based angle is within 1.0° of the true one (median; 90th percentile 3.9°). The gate would have stopped 30 confirmations, of which 25 failed.
- **Limits.** 600 s mission budget, 3 recovery cycles per run, 120 s stagnation limit. Running out of exploration before all signs are found ends the run as *incomplete*.
  - Progress, for the stagnation limit, means arriving at a navigation goal, finishing a sweep or an accepted registration.
  - Since 3 Dec, time stopped for a sign (waiting for the stop, turning to it, confirming it) is left out of the 120 s. `summary.json` reports that time as `sign_stop_s`. A wall-view start turn is not a sign stop.
  - Reason: with separate far attempts one board can take 8 confirmation stops of about 10 s each. In a rerun on 3 Dec (`v3r_blocked_baseline_01`), one ELECTRIC board failed 6 confirmations in a row (4 far, 2 near). That was 69 s of a 120 s stretch without progress, and the run ended as stagnant at 283 s; without the sign stops the stretch was about 51 s. The longest such stretch in D's six blocked runs of 3 Dec was 79 s.
- **Sign motion** ([sign_motion.py](03_src/mission_control/sign_motion.py)):
  - First a full start-up sweep. After stopping, the robot turns the camera to the sign and skips the turn if it is within 8°.
  - It makes one 8° offset retry per stop and compensates the measured 5° Spin overshoot.
  - A far success preserves all unused near attempts. In `START_CONFIRM`, the legacy `attempt` field counts near starts and can show 0 for a far start. Use `far` and `far_attempts` for the far counter.
  - Spin speed is limited to 0.5 rad/s, but only in C's per-run simulation copy; the team launch file is unchanged.

### 4.3 Strategies: Baseline and Proposed

Both strategies share all of the above: frontier scoring, navigation, sweeps, confirmation, recovery,
cleanup and wall view. The **only** difference is whether the robot may change its goal while driving
to an ordinary frontier.

- **Baseline** keeps its goal until it arrives, fails or times out.
- **Proposed** ([strategies.py](03_src/mission_control/strategies.py), [proposed.py](03_src/ros/g13_mission/g13_mission/proposed.py)). After holding a frontier goal for at least 5 s, it re-assesses on one map snapshot:
  - Let V be the unknown area still visible from the current goal.
  - If V < T, and another ordinary frontier is reachable on the safe grid with expected gain ≥ T, the robot requests a switch. The best-scoring alternative wins.
  - No switch is made within 2 m of the current goal, or during cleanup, revisits, wall view or confirmation.
  - The new goal is sent only after the old goal's cancel is acknowledged.
  - The abandoned goal cools down for 30 s and is not counted as a failed visit.

The group retained the following Proposed parameters for the 3 December freezes. Their original selection used historical logs. [Configuration](03_src/ros/g13_mission/config/mission.yaml) · [Pilot evidence](05_validation/results/proposed_20261130/offline_evidence.md)

| Parameter | Value | Meaning |
|---|---|---|
| `proposed.threshold_m2` | 0.25 m² | switch threshold T for the current goal's remaining value |
| `minimum_hold_s` | 5 s | earliest re-assessment after a goal is sent |
| `proposed.min_goal_distance_m` | 2.0 m | no switch when the robot is this close to its goal |
| `proposed.max_switches` | 3 | effective switches allowed per run |
| `proposed.result_ttl_s`, `max_map_lag`, `retry_interval_s` | 3 s, 3 maps, 5 s | freshness and pacing of the background computation |

### 4.4 Target register and sign identity

- **Register** ([target_register.py](03_src/target_register/target_register.py)). It accepts only required signs with valid map-frame evidence. Records are immutable and de-duplicated. It exports B's CSV format: `target_id,class_label,stamp,x,y,z,frame_id,image_ref`.
- **Confirmation.** A sign needs at least 3 distinct image timestamps taken during the attempt. The largest pairwise 3-D spread between them must be below 0.3 m. The mean position is registered.
- **`trust_id` mode.** Uses the detector's IDs; they must match the scene inventory.
- **`class_position` mode.** Used with A's continuous detector, which sends empty IDs.
  - Same-class sightings within 0.5 m belong to one sign instance.
  - An instance is created **only after an accepted registration**. Before that, a sighting just holds a slot for 2 s, so a noisy first sighting cannot use up a class slot.
  - Exported IDs look like `C_VALVE_1`. B's scorer matches them to the truth by class and position, one to one.
- **Localization epochs.** `targets.json` records the SLAM epoch of each registration and any jumps that happen after it.

### 4.5 ROS 2 node: [03_src/ros/g13_mission](03_src/ros/g13_mission)

- **Package.** An `ament_python` package built in B's colcon workspace. It installs the original algorithm directories, so there is no duplicated algorithm code.
- **Execution.** One `SingleThreadedExecutor` timer owns the only dispatch into the core, and all timing uses simulation time.
  - The mission starts only after inputs are healthy and Nav2's lifecycle nodes are ACTIVE.
  - There is no `/cmd_vel` publisher; all motion goes through Nav2 actions.
- **Verified stop.** All motion goals must reach a terminal result, and fresh odometry must stay below 0.02 m/s and 0.05 rad/s for 1 s.
- **SLAM jump guard.** A 5 Hz window on `map→odom` detects jumps of ≥0.5 m or ≥5° within 2 s.
  - On a jump the node stops any confirmation, drops old image evidence without counting the attempt, and waits for the transform to settle: 3 s below 0.05 m and 1°, with a 15 s timeout.
  - It then re-expresses sign instances through the measured SE(2) change. The summary marks the run as `localization_suspect`. Switch: `slam.guard_enabled`.
- **Outputs per run.** Written to `results/<run_id>/`:
  - `summary.json` (end reason, registered signs, time, distance, verified stop, switches, jumps, wall statistics);
  - `targets.csv` and `targets.json`;
  - `events.jsonl`, `transitions.jsonl`, `nav_goals.jsonl`, `adapter.jsonl`, `observations.jsonl`, `telemetry.jsonl`;
  - the final map (`.npy`, `.pgm`, `.yaml`) and parameter provenance.

### 4.6 Test harness and pinned team versions

- **Test entry.** [scripts/live.sh](03_src/ros/g13_mission/scripts/live.sh) runs [run_live_test.py](03_src/ros/g13_mission/scripts/run_live_test.py).
  - Tests: `exploration`, `mvp`, `fault` and `search`.
  - Options: `--scene branch|loop|blocked`, `--strategy baseline|proposed`, `--detector legacy|continuous`, `--association-mode`, `--motion-validation`, `--record-slam-inputs`, `--slam-params-file`, `--log-root`.
- **Pinned team versions.** Teammates' code is pinned in [source_versions.json](06_experiments/mission_integration_20261124/source_versions.json) and [teammate_sources_sha256.json](06_experiments/mission_integration_20261124/teammate_sources_sha256.json). Every run records the versions and C's source hashes in its `test_context.json`.

| Part | Branch | Commit |
|---|---|---|
| C mission code and test entry | `features/C_mission_planning` | `4749fd1` (fourth freeze; later commits add records only) |
| B localization / SLAM / target mapping | `feature/b-runtime-id-evaluation` | `60116ee` (PR #8 merged; `slam.yaml` = S1) |
| A continuous detector (`--detector continuous`) | `features/A_vision_continuous` | `18ed6ef` |
| A single-sign detector (`--detector legacy`) | `features/A_vision` | `6306b80` |

## 5. Results (simulation)

### 5.1 Unit tests

Current suites at `4749fd1`:

| Suite | Result |
|---|---|
| mission_control | 138/138 |
| frontiers | 65/68 (needs NumPy/SciPy) |
| target_register | 17/17 |
| ros/g13_mission/tests | 111/111 (needs ROS message types) |

The 3 frontier errors are in `test_layout_evaluation`, which looks for A's world files at an outdated
path. They are unrelated to the mission code. The suites grew with each step: 60 core tests on
15 Nov, 152 tests on 24 Nov, 172 on 26 Nov, 234 after the motion work and 266 after Proposed.
Unit tests use simulated events and mock actions; they are not live evidence.

### 5.2 Frontier exploration (14–18 Nov, before team integration)

One autonomous run per layout from the spawn point, with C's own Nav2/SLAM configuration:

| Metric | Branch | Loop | Loop with obstacles | Blocked (2nd run) |
|---|---:|---:|---:|---:|
| Reachable-area coverage | 100 % | 100 % | 100 % | 100 % |
| Indoor coverage, incl. wall-adjacent cells | 98.61 % | 99.71 % | 99.41 % | 98.67 % |
| Navigation goals succeeded / sent | 9 / 9 | 14 / 14 | 16 / 16 | 15 / 15 |
| Distance | 20.68 m | 41.99 m | 56.24 m | 58.29 m |

- The first blocked-layout run stopped early at 41.30 % reachable coverage after a clearance-check failure. It is kept, and the second run does not hide it ([blocked_headless_validation.md](05_validation/results/blocked_headless_validation.md)).
- Problems fixed on the way:
  - false frontiers along walls;
  - TF lag of up to about 1.47 s that aborted navigation;
  - repeated visits (route length 42.88 m → 21.20 m);
  - low wall-adjacent coverage;
  - long cleanup detours (33.27 m → 6.02 m on the obstacle map).
- Reports: [frontier](05_validation/results/frontier_validation.md) · [TF fix](05_validation/results/tf_fix_validation.md) · [shared frontier](05_validation/results/shared_frontier_validation.md) · [cleanup](05_validation/results/cleanup_validation.md) · [two layouts](05_validation/results/two_layouts_validation.md) · [cleanup efficiency](05_validation/results/cleanup_efficiency_validation.md) · [bounded cleanup](05_validation/results/bounded_cleanup_validation.md)

### 5.3 ROS integration on B's launcher (24 Nov)

There were three acceptance runs; all 8 attempts, including failed starts, are kept in
[mission_node_20261124/validation.md](05_validation/results/mission_node_20261124/validation.md).

- **Exploration without detector** ([c_branch_b_default_06](results/c_branch_b_default_06/summary.json)).
  - Ended `exploration_exhausted_incomplete` after 121.2 s and 16.65 m, with a verified stop.
  - Indoor coverage was 99.78 % and reachable coverage 100 %.
  - 3 of 6 navigation goals aborted on TF errors (Nav2 102) under B's default SLAM settings.
- **Single-EXIT MVP** ([c_single_exit_mvp_01](results/c_single_exit_mvp_01/targets.csv)). A's real image detection gave three distinct frames and one confirmation. The run was `COMPLETED` in 7.2 s with a verified stop.
- **Camera dropout** ([c_camera_dropout_01](results/c_camera_dropout_01/summary.json)). Camera delivery to C was withheld for 6 s. The node entered `HALT_RECOVER` at 8.2 s, verified the stop at 9.6 s and resumed exploration at 12.6 s.

### 5.4 TF and WSL clock investigation (26–29 Nov)

- **SLAM TF settings** ([tf_comparison_20261126](05_validation/results/tf_comparison_20261126/conclusions.md)). B's default SLAM settings were compared with `restamp_tf: true` + `transform_timeout: 2.0`, three runs each.
  - Nav2 102 aborts were 6/19 vs 6/17, so the change brought no improvement.
  - Run `tf_restamp_02` exposed the blocked-sweep loop, which was fixed with `SWEEP_FAILED`.
- **WSL clock** ([b_tf_probe_20261129](05_validation/results/b_tf_probe_20261129/results.md), [wsl_clock_check_20261129](05_validation/results/wsl_clock_check_20261129)). B's probe on my host linked the `map→odom` gaps to the WSL system clock.
  - In one run the clock stepped back by 1.2–1.5 s about every 32 s. Each of the 4 steps matched a `map→odom` gap, and three of them aborted Nav2 goals. What steps the clock was not identified.
  - Later runs were made with `systemd-timesyncd` inactive and with clock-step monitoring. The motion and pilot batches recorded 0 backward steps.

### 5.5 Motion behaviour and wall view (29–30 Nov)

Both batches used A's old detector `6306b80` and no seed control.

| Run | Result |
|---|---|
| [motionfix_branch_01](results/motionfix_branch_01/summary.json) | 3/3 registered in 308.8 s, 21.9 m |
| [motionfix_loop_01](results/motionfix_loop_01/summary.json) | 6/6 registered in 559.8 s, 59.1 m |
| [motionfix2_branch_02](results/motionfix2_branch_02/summary.json) | 3/3 registered in 131.2 s |
| [motionfix2_loop_02](results/motionfix2_loop_02/summary.json) | 5/6 at the 600 s budget; one ELECTRIC never confirmed |

- Horizontal registration errors against truth, computed after the run, were mostly 1.5–6.8 cm; the worst was 22.9 cm.
- After the second fix round:
  - post-turn heading error fell from about −5.5° to within ±2°;
  - wall-viewpoint selection fell from 6.9–8.2 s to 2.0–2.4 s per call.
- Two attempts are kept as failures: `motionfix2_branch_01` used an invalid DDS domain, and `motionfix2_loop_01` was interrupted by a power-off.
- Reports: [motion_update](05_validation/results/motion_update_20261129/validation.md) · [fix 1](05_validation/results/motion_review_fix_20261129/validation.md) · [fix 2](05_validation/results/motion_review_fix2_20261129/validation.md)

### 5.6 Baseline vs Proposed (30 Nov – 2 Dec)

Signs registered per run (`budget` = ended at the 600 s budget). Each cell lists the runs in order.

| Batch | Scene | SLAM | Baseline | Proposed |
|---|---|---|---|---|
| pilot, 30 Nov | branch | S0 (B default) | 2/3 budget · 2/3 budget | 3/3 in 198 s · 3/3 in 109 s |
| pilot, 30 Nov | loop | S0 | 6/6 in 564 s · 5/6 budget | 6/6 in 529 s ¹ · 5/6 budget |
| SLAM control, 30 Nov – 1 Dec | loop | S0 | 5/6 · 4/6 (both budget) | 5/6 · 5/6 · 5/6 · 6/6 in 417 s · 5/6 · 5/6 ² |
| SLAM control, 30 Nov – 1 Dec | loop | S1 | 6/6 in 461 s · 5/6 budget | 5/6 · 4/6 (both budget) |
| S1 regression, 1 Dec | branch | S1 | 3/3 in 253 s | 3/3 in 218 s |
| S1 regression, 1 Dec | blocked ³ | S1 | 4/6 budget | 3/6 budget |
| pinned-version smoke, 2 Dec | branch | S1 (B `60116ee`) | – | 3/3 in 82 s |

¹ The offline review found that these 6 registrations are only 5 physical signs: one VALVE was
registered twice after a SLAM jump ([review_20261130](05_validation/results/pilot_20261130/review_20261130/README.md)).
² Includes the four `cap_*` runs recorded to capture a SLAM jump; `cap_04` caught one at 599.0 s.
³ In `blocked` one sign is unreachable by design, so at most 5/6 is possible.

The detector was A `ea4a210` in the first three batches and `18ed6ef` in the smoke run.
All runs: [results/](results/) · pilot report: [pilot_20261130](05_validation/results/pilot_20261130/README.md), [side-by-side metrics](05_validation/results/pilot_20261130/pilot_comparison.md).

**What the switching actually did.** There were 9 effective switches in 15 Proposed runs, at most 1 per run.

- 4 reached the new goal.
- 4 were interrupted on the way by a sign candidate, which is normal behaviour.
- 1 aborted with Nav2 error 103.

Proposed **never switched on the branch map**. In the pilot, every low-value moment on branch happened within the 2 m guard.

**What this does and does not show.** Seeds were not controlled and each cell has only 1–2 runs. On
branch the two strategies differed without any switch (Baseline missed EXIT after its 4 attempts), so
the differences come from routes and sign encounters, not from switching. These runs are pilots for
choosing thresholds; **they do not show that either strategy is better.**

### 5.7 SLAM loop-closure variants

- **S1 values.** S1 ([04_config/slam_variants/S1.yaml](04_config/slam_variants/S1.yaml)) tightens loop-closure matching against B's original S0:

  | Parameter | S0 | S1 |
  |---|---|---|
  | coarse / fine match response | 0.35 / 0.45 | 0.5 / 0.6 |
  | minimum chain size | 10 | 20 |
  | search distance / space | 3.0 / 8.0 m | 1.5 / 4.0 m |

- **Runs.** Eight loop runs compared S0 and S1 online (`results/slamctl_*`). No SLAM jump occurred in them; jumps had appeared in the pilot loop runs.
- **Adoption.** B adopted S1 in `60116ee`, and C's entry now uses it without an override.

## 6. How to build and run

Requirements: Ubuntu 24.04 (WSL2 was used), ROS 2 Jazzy, Gazebo Harmonic, slam_toolbox 2.8.5, Nav2 1.3.13,
Python 3.12 with NumPy and SciPy (OpenCV and PyYAML for A's detector).

Build C in the same colcon workspace as B, with a normal build (not `--symlink-install`):

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/B/members/yuxuan_lu/localization
colcon build --base-paths src /path/to/03_src/ros/g13_mission
source install/setup.bash
```

Unit tests, from the repository root:

```bash
for s in mission_control frontiers target_register ros/g13_mission/tests; do
  python3 -B -m unittest discover -s "03_src/$s" -p 'test_*.py'
done
```

One live run (Gazebo). Use a new `--run-id` and an unused `--domain` for every run, and only one run at a time:

```bash
bash 03_src/ros/g13_mission/scripts/live.sh --test search --motion-validation \
  --scene branch --strategy proposed --detector continuous --record-slam-inputs \
  --run-id my_branch_proposed_01 --domain 201 --log-root /path/to/test_logs
```

More detail on launching, identity modes and stop guarantees: [g13_mission/README.md](03_src/ros/g13_mission/README.md).

For the team's batch runs, the confirmed parameters, launch commands, Baseline/Proposed difference, and switching, stop and recovery rules are summarised (in Chinese) in [b_d_strategy_brief_20261203](05_validation/results/b_d_strategy_brief_20261203/README_CN.md).

## 7. Open items and known limitations

**Still to do**

- **Formal experiments.** D retests with the pinned versions in §4.6.
  - The planned matrix was 3 layouts × 2 starts × 3 noise seeds × 2 strategies = 36 runs ([06_experiments/README.md](06_experiments/README.md)).
  - The current launcher has one spawn per scene and no seed parameter, so the matrix becomes scene × strategy × repeats. The group has to decide the number of repeats.
- **Position scoring.** The group uses same-class one-to-one 3D matching to sign-face centres with fixed spawn alignment. Report the number matched within 10 cm as the primary result and the 25 cm count alongside it. Outside tolerance the prediction is a false positive and the unmatched truth is a false negative. See the strategy brief §8.1–8.3.
- **Write-up.** Report chapter ([07_report/outline.md](07_report/outline.md)), handover checklist and one teammate peer review.

**Known limitations**

- **Duplicate registrations.** A sign can still be registered twice if SLAM drift between two confirmations exceeds the 0.5 m association radius. The jump guard corrects sudden jumps, not slow drift.
- **Detection blind spot.** The pilot review found no detections in 683 near-frontal frames at 1.6–3.0 m with the earlier detector `ea4a210`. A's `18ed6ef` targets the IPPE ambiguity behind this, but it has only been checked in one branch smoke run.
- **Missed signs.** Some signs on loop and blocked are seen only from far away or at steep angles before the budget runs out (ELECTRIC signs in particular).
- **Smaller issues:**
  - Spin still overshoots by about 6° against the 5° compensation;
  - selection timeouts still use recovery attempts;
  - the planner's `worldToMap failed` warnings appear in every scene and are not investigated;
  - Gazebo exits with −11 on SIGINT after a verified stop.
- **Outdated docs.** [g13_mission/README.md](03_src/ros/g13_mission/README.md) still says that Proposed is not implemented. This README is the current description.

**Done locally but not yet in this branch:** the SLAM jump-guard validation and replay analysis,
the SLAM parameter-control report with its replay kit, the S1 regression report, the B-pin smoke
check, and the handoff package for D.

## 8. Development timeline

| Date | Commit | Work |
|---|---|---|
| 31 Oct | [fe9c1f9](https://github.com/CelistaLu/IR-GROUP-13/commit/fe9c1f9) | Workspace structure for part C |
| 15 Nov | [2b035a4](https://github.com/CelistaLu/IR-GROUP-13/commit/2b035a4) | Frontier exploration, pure-Python state machine with Baseline (60 tests), target register, interface form |
| 16 Nov | [61adb04](https://github.com/CelistaLu/IR-GROUP-13/commit/61adb04) | Frontier, TF-fix, cleanup and two-layout validation records; Chinese overview |
| 24 Nov | [1c5a803](https://github.com/CelistaLu/IR-GROUP-13/commit/1c5a803) | Blocked-layout frontier and SLAM test evidence |
| 26 Nov | [c738644](https://github.com/CelistaLu/IR-GROUP-13/commit/c738644) | ROS 2 mission node, text IDs and B's CSV, confirm-before-create sign association, 24 Nov live validation |
| 26 Nov | [b872e9d](https://github.com/CelistaLu/IR-GROUP-13/commit/b872e9d) | `SWEEP_FAILED` handling; default vs restamp SLAM TF comparison |
| 26 Nov | [9a4cea5](https://github.com/CelistaLu/IR-GROUP-13/commit/9a4cea5) | Local paths hidden in older files |
| 29 Nov | [079b52d](https://github.com/CelistaLu/IR-GROUP-13/commit/079b52d) | B's TF stall probe on my host; WSL clock-step evidence |
| 30 Nov | [b66dd8a](https://github.com/CelistaLu/IR-GROUP-13/commit/b66dd8a) | Start-up sweep, sign turning, retries and revisits, camera wall view; motionfix runs |
| 2 Dec | [9d8b064](https://github.com/CelistaLu/IR-GROUP-13/commit/9d8b064) | Proposed strategy, SLAM jump guard, blocked scene and SLAM recording in the test entry, S1 variant |
| 2 Dec | [d26f2b7](https://github.com/CelistaLu/IR-GROUP-13/commit/d26f2b7) | A continuous detector pinned at `18ed6ef` |
| 2 Dec | [ab5b10d](https://github.com/CelistaLu/IR-GROUP-13/commit/ab5b10d) | B pinned at `60116ee` (S1 SLAM, empty-ID detections accepted by default) |
| 3 Dec | [6275902](https://github.com/CelistaLu/IR-GROUP-13/commit/6275902) | Proposed evidence: threshold notes, pilot batch, 15 Proposed runs |
| 3 Dec | [b112979](https://github.com/CelistaLu/IR-GROUP-13/commit/b112979) | The 11 Baseline runs that pair with them |
| 3 Dec | [be2e98d](https://github.com/CelistaLu/IR-GROUP-13/commit/be2e98d) | First freeze manifest and per-run check (code `ab5b10d`) |
| 3 Dec | [df89566](https://github.com/CelistaLu/IR-GROUP-13/commit/df89566), [2207566](https://github.com/CelistaLu/IR-GROUP-13/commit/2207566) | Confirmation range and angle gates, square-on revisit; second freeze |
| 3 Dec | [25c3d6f](https://github.com/CelistaLu/IR-GROUP-13/commit/25c3d6f), [eb76d6a](https://github.com/CelistaLu/IR-GROUP-13/commit/eb76d6a) | Separate far-confirmation budget, sign stops out of the stagnation clock; third freeze |
| 3 Dec | [4749fd1](https://github.com/CelistaLu/IR-GROUP-13/commit/4749fd1) and the next commit | Far confirmations held as provisional, near registration first, far fallback at the end; fourth freeze |

## 9. Repository map

| Path | Contents |
|---|---|
| [00_reference](00_reference) | Group proposal |
| [01_planning](01_planning) | Task checklist, state-machine draft, decision log (early drafts, not kept up to date) |
| [02_interfaces](02_interfaces) | Interface contract and the A/B interface form |
| [03_src/frontiers](03_src/frontiers) | Frontier extraction and scoring, cleanup, wall view, revisit, evaluation scripts |
| [03_src/mission_control](03_src/mission_control) | State machine, strategies, sign motion, tests |
| [03_src/target_register](03_src/target_register) | Target register, demo, tests |
| [03_src/ros/g13_mission](03_src/ros/g13_mission) | ROS 2 node, Proposed adapter, SLAM jump guard, test harness scripts, tests |
| [04_config](04_config) | Early Nav2/SLAM TF config, parameter inventory, SLAM variant S1 |
| [05_validation/results](05_validation/results) | Validation reports and evidence, one folder or file per round |
| [06_experiments](06_experiments) | Experiment plan; pinned teammate source versions and hashes |
| [07_report](07_report), [08_handover](08_handover) | Report outline and handover checklist (to be filled) |
| [results](results) | Mission outputs of every live run kept in this branch |

## 10. Record-keeping conventions

- Failed and interrupted runs are kept next to the successful ones; no run was rerun to replace a bad result.
- Ground truth is read only after a run, for evaluation.
- Local user-directory paths in uploaded logs were replaced with `/workspace/IR_project`, `C:\workspace\IR_project` or `/home/user`. SHA256 lists inside the records refer to the original bytes. What was left out of each upload, and why, is listed in the upload manifests in [05_validation/results](05_validation/results).
