# Fixes for review issues and online validation (2026-11-29)

Environment: C's Windows 11 + WSL2, ROS 2 Jazzy / Gazebo simulation, not a physical robot. The detector is still A's old version `6306b80` (three nodes). Run after the clock synchronisation fix. One run each on the branch map and the loop map; random seeds not controlled.

The previous step's implementation is in `../motion_update_20261129/`. This directory only records the post-review fixes and validation.

## Changes (`source.diff`, pre-change copies in `before/`)

1. `wall_view.py`: added `min_gain_m = 0.4`; viewpoints promising too little new wall length are not generated; `node.py` uses the same threshold when restoring wall goals.
2. `sign_motion.py`: the offset retry is placed on the opposite side of the "current heading deviation", guaranteeing a turn of about 8° or more.
3. `state_machine.py`: the first arrival at a wall viewpoint also goes through starting-heading alignment first.
4. `run_live_test.py`: added `--no-wall-view` (not used online this round). `node.py`: added a `wall_selection` timing log.

The prompt omitted the minimum new-length threshold, and the wording for the offset direction was not precise; issues 1 and 2 partly stem from the prompt.

## Offline checks

- Unit tests 226/226 passed (`unit_tests.log`). 4 new tests; because of the new arrival flow, 3 wall-view state machine cases or helpers were adjusted, and the wall-goal restore validity case now judges by 0.4 m.
- The new tests fail on the pre-change code (offset, first alignment, minimum threshold, restore validity). That comparison ran in a temporary directory, and several cases that read historical data errored because of missing paths, unrelated to the changes; that terminal output was not saved separately.
- Offline replay (`offline_after_fix.log`, `offline_after_fix_summary.txt`): the three branch-map trajectories get 19/20/21 viewpoints; with the first-alignment time assumption added, the estimated missions are 417/511/529 s (with the 60 s margin 477/571/589 s). The two loop-map trajectories still exceed 600 s.
- After rebuilding, 41 pairs of source and installed files match (`install_check.json`).

## Online results

Windows clock offset before each run: -45 ms, -57 ms. 0 clock jump-backs in both runs.

| | Branch map `motionfix_branch_01` | Loop map `motionfix_loop_01` |
|---|---|---|
| Termination reason | All registered | All registered |
| Registered | 3/3 | 6/6 |
| Standstill verification | Passed | Passed |
| Mission simulation time (budget 600 s) | 308.8 s | 559.8 s |
| Distance | 21.86 m | 59.08 m |
| Recoveries / sweep failures | 0 / 0 | 0 / 0 |
| Navigation 102 / extrapolation error logs | 0 / 0 | 0 / 0 |
| Horizontal registration error | 1.5–5.5 cm | 1.5–6.8 cm; the two VALVE signs 13.7 and 22.9 cm |

Comparison: earlier `class_position` runs on 11-29 got 1/3 on the branch map and 1/6 in each of two loop-map runs. Those three were affected by clock jump-backs and had different motion logic; this is not a controlled comparison, and the improvement cannot be attributed to any single change.

## Acceptance items

| Item | Result |
|---|---|
| a Opening sweep | Interrupted both times by finding EXIT, then a full re-sweep (360.8°, 359.8°) |
| b Rotation speed | Command and wheel odometry max 0.500 rad/s; 0 sweep timeouts |
| c Alignment after stopping | 3 actual alignment turns on the loop map, with a deviation of 5.0–5.9° (<10°) when confirmation started. On the branch map all alignments were skipped within 8° |
| d Retries and revisits | Branch map: 1 offset retry, cooldown and translation gates each blocked once, 1 revisit; EXIT registered on the 3rd attempt (after the revisit arrived). At most 3 attempts per sign. On the loop map all 6 confirmations succeeded at once, not triggered |
| e End and standstill | Passed |
| f TF-type 102 | 0 |
| g Wall statistics | Loop map: 10 sent, 9 arrived, 0 rejected; total length 71.2 m, seen 30.7 m, abandoned 2.6 m, remaining 38.0 m. The branch map finished before entering wall view |
| h Offline ground-truth "valid view" | Using online camera frame poses: branch map 2/3, loop map 5/6. This criterion is stricter than what the detector can actually recognise (some signs not meeting it were still registered) |
| i Time budget | Neither ended because of the budget |

The trigger phases of the 6 loop-map signs are in `phase_timeline.txt`: signs 5 and 6 were found during a wall viewpoint sweep and on the way to a wall viewpoint respectively. No control run with wall view turned off was done.

## Were the three fixes exercised online

1. **Minimum threshold:** the 10 wall viewpoints promised 0.65–1.94 m of new length. There is no online control without the threshold.
2. **Offset on the opposite side:** the only online retry turned 12.6°; in that case the old and new rules give the same result, **the distinguishing case was not triggered online**, and it is covered only by unit tests.
3. **Alignment on first arrival:** the median arrival error before alignment was 11.2°, max 39.0° (larger than the roughly 14° previously stated from the Nav2 tolerance); when the small arc started, the median error was 5.8°, max 7.3°. A clear improvement, but the set 2° tolerance was not reached. There is also a residual of about 5–6° after turning towards a sign; the cause was not investigated.

## Unresolved

- **Wall viewpoint selection is too slow (priority):** 10 times on the loop map, 7.6–8.2 s each (maximum total delay 8.4 s), against a total selection limit of about 9.6 s including Nav2 planning. The 10 selections took 75.6 s in total, about 14% of the mission time. There was no timeout this time, but the margin is small, and only about 40 s of budget was left when the mission ended. A larger map or a slower machine might time out repeatedly. Not called on the branch map this time.
- **Large position error for the two VALVE signs:** `position_error.txt`. Viewing distances 1.18 m and 1.75 m. The first sign's error is mainly lateral to the line of sight (21 cm). It may be related to map/pose offset at the time, **not confirmed**. With B's example matching tolerance of 0.10 m these two fail; with the suggested 0.3 m they pass. The tolerance is not yet frozen.
- The revisit move of 0.2 m is smaller than Nav2's goal tolerance of 0.25 m (unchanged).
- One run each, so no success rate can be given. Recognition-related results need retesting after switching to ArUco.

## Re-checking

`run_motion.sh`, `step_watch.py` (running); `analyse_run.py`, `phase_timeline.py`, `position_error.py` (analysis); each run's `*_analysis.json`; raw logs are in `runs/` and `../../../results/motionfix_*`. Offline ground truth is used only for evaluation.
