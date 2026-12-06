# Second round of review fixes (2026-11-29)

Scope: the 4 issues found by reviewing the `motionfix_branch_01` / `motionfix_loop_01` logs. **Only offline unit tests and offline map reproduction were done; nothing was rebuilt or installed, and no new simulation was run.** All "online" data below come from those two earlier runs.

Pre-change copies: `before/03_src/` (66 files, hashes in `before_sha256.txt`). Full diff: `source.diff` (9 files, +282 / −36 lines). Post-change hashes: `after_sha256.txt`.

## 1. The revisit did not actually change position

- Evidence: in the branch run, the revisit goal was 0.20 m from the failure pose, but the robot actually stopped 7.8 mm from the failure pose. B's `general_goal_checker.xy_goal_tolerance` = 0.25 m (`tb3_demo.yaml`), larger than the 0.2 m move, so arrival was declared as soon as it set off.
- Fix (`revisit.py`): plan for the worst case "Nav2 may stop at any point inside the tolerance circle". Planned move = `shift_m + arrival_tolerance_m` (default 0.45 m); when moving towards the sign, the planned distance is at least the minimum distance plus the tolerance, otherwise it backs off instead. This way, wherever it stops inside the tolerance circle, it is at least 0.2 m from the failure pose and at least the minimum distance from the sign. The in-place fallback rule is unchanged.
- New parameter: `sign.revisit_arrival_tolerance_m = 0.25`, which must match B's Nav2 tolerance; B's files were not changed this round.
- Arrival log (`node.py`): `revisit_arrival` adds `planned_displacement_m`, `arrival_displacement_m`, `arrival_sign_range_m`, `original_pose_fallback`, `displacement_short`.
- Side effect (implementation choice): taking the branch case as an example (1.4 m from the sign at failure), the new goal backs off to 1.85 m, farther than before. The recognition distance after switching to ArUco is still unknown; this distance can be adjusted by parameter.

## 2. Wall viewpoint selection was slow, and the top 3 candidates were near-duplicates

- Evidence: online each call took 6.9–8.2 s, computing 550–810 candidates but using only the top 3. Offline reproduction with the final loop map: 6.1 s, 1268 candidates; #1 and #3 were 5 cm apart with 94% target overlap.
- Fix (`wall_view.py`):
  - Line-of-sight check results are cached (`_los`) and cleared when the map updates. `frontier_cleanup.clear_view` itself is unchanged.
  - Seed points are taken along each wall segment at `wall.seed_spacing_m = 0.2`. If a seed point has no feasible view, the next element takes over. Setting it to 0 restores per-cell seeds.
  - Deduplication after sorting: a candidate is dropped when its targets overlap an already kept candidate by more than `wall.max_target_overlap = 0.5` of the smaller target set. Setting it to 1 turns deduplication off. The ranking formula is unchanged.
- Offline timing (`wall_selection_timing.txt`, same map, nothing seen yet, i.e. the slowest case):

| Setting | Candidates | First computation | Recomputation with unchanged map | Best single-point new wall length |
|---|---:|---:|---:|---:|
| Before the change | 1268 | 6.1 s | — | 1.65 m |
| Cache only | 1268 | 3.5 s | 0.22 s | 1.65 m |
| Cache + seed spacing | 314 | 1.5 s | 0.03 s | 1.60 m |
| Default (plus deduplication) | 63 | 1.5 s | 0.02 s | 1.60 m |

  After deduplication the top 3 overlap 0% pairwise and are 0.31–2.31 m apart. Seed spacing reduces the best single point's new wall length by about 3%. In an online run the map keeps updating, so each round will be close to the "first computation" time.

## 3. Systematic turning overshoot

- Evidence: online TF shows that after alignment turns of 19.9° / 14.7° / 10.6°, the error when confirmation started was −5.9° / −5.0° / −5.5° (direction reversed); the offset retry was commanded 12.6° and ended 13.7° away from the alignment direction. Integrating `/cmd_vel` up to the next action, every Spin of 10°–360° overshot the target by 3.0–6.7°, median about 5.5°. The mechanism (Spin control period or deceleration) was not verified.
- Fix:
  - `sign_motion.compensated_turn`: the commanded angle is shortened by `motion.spin_overshoot_deg = 5`, but by at most half, and never reversed. Used for sign alignment, offset retries and small-arc start restoration; the 360° sweep and the +40° small arc themselves are not compensated.
  - Offset retry: `sign.retry_fit_margin_deg = 5`, requiring the sign to still be fully in frame when stopping within ±5° of the planned heading. With the default 60° camera, the vertical limit takes effect first, so this margin only changes the result when the field of view is narrower (covered by a unit test).
  - `wall.start_tolerance_deg` changed from 2° to 4° (implementation choice): the original 2° is below the accuracy Spin can achieve (median residual 5.8°).
- Log: `sign_turn` and `restore_arc_start` add `commanded_yaw`, which can be compared with `relative_yaw`.
- Not validated: there are no online data for turns below 10°, so whether the compensation is suitable awaits online validation; whether the overshoot varies with scene or load is also unknown.

## 4. Wrong log reason when a revisit cannot get a slot

- Fix (`node.py`): when no slot is available, `NAV_ARRIVED` no longer carries `target_id`, so the state machine records `revisit_slot_unavailable`. The old code carried `target_id=None`, which was recorded as `not_required`; and if None happened to be among the required IDs, it would even be treated as a target to confirm. The log reason no longer reuses the `last_reason` left over from the previous association: when the entry has been released or has reached its attempt limit it writes `entry_released_or_attempt_limit`, otherwise it writes the reason returned by this claim.
- The state machine is unchanged; only one new case was added to lock in this convention.

## Unit tests

| | State machine and sign geometry | Frontier and viewpoints | Registration | ROS adapter | Total |
|---|---:|---:|---:|---:|---:|
| Before the change (reproduced this round, `unit_tests_before.log`) | 94 | 56 | 16 | 60 | 226/226 |
| After the change (`unit_tests_after.log`) | 97 | 59 | 16 | 62 | 234/234 |

Run under WSL/Jazzy loading the source directly, with no skips. 8 new tests. Running the new tests on the pre-change code (`new_tests_on_old_code.log`, `tools/new_tests_on_old.sh`): the new revisit, wall, turn compensation and revisit-slot tests all fail. Another 8 old cases that read historical data errored only because those data paths were missing in the temporary directory, unrelated to this round's changes: 2 cleanup efficiency, 1 cleanup, 1 selector replay, 3 layout evaluation, 1 simulation copy.

Adjusted old cases:
- `test_revisit.py`: the helper passes `arrival_tolerance_m=0` by default, so the original 4 cases keep checking the original geometry (the new behaviour is covered by new cases).
- `test_action_adapter.py`: two pure-geometry cases (turning across ±180°, relative angle of the small-arc start) add `turn_overshoot = 0`, with assertions unchanged. The revisit claim case now uses the shared helper, adds `failed_pose` and the target coordinates, keeps the original assertions, and adds a displacement assertion.

## Online validation (WSL2 + Gazebo simulation, not a physical robot)

Run time: 2026-11-29 04:47–05:01; loop_02 from 2026-11-30 00:09.

Preparation:
- `rebuild.sh` succeeded, and 41 pairs of source and installed files match (`install_check.json`). Checked again before rerunning loop_02, still matching (`install_check_before_loop_02.json`).
- The Windows clock offset was measured before each run: −0.116, −0.118, −0.123 and −0.237 s in order (`clock_before_*.txt`), all within the 0.3 s gate; the last one was larger than the earlier ones. Clock jump-backs were 0 in every run.
- The detector is still A's old version, random seeds were not controlled, and each scene has only one complete valid run.

| Run | Result |
|---|---|
| `motionfix2_branch_01` | **Failed because of my parameter error.** Domain 241 was used, above Fast DDS's limit of 232; it exited 2 s after launch and the simulation never ran. The record is kept. |
| `motionfix2_branch_02` (domain 214) | Passed: all registered (3/3), 131.2 s, standstill verification passed, 0 recoveries, 0 sweep failures or timeouts, 0 error 102. It never entered the wall phase and did not trigger a revisit. |
| `motionfix2_loop_01` (domain 215) | **Interrupted by a Windows shutdown.** System event 1074 shows that at 2026-11-29 05:01:32 someone ran "Shut down" from the Start menu as the locally logged-in user. At the interruption the mission had run 583.8 s with 5/6 registered, and no summary.json was written. Only the logs before the interruption are used as supplementary evidence. |
| `motionfix2_loop_02` (domain 216) | The test script passed. **The mission ended at the 600 s time budget** (601.8 s), with 5/6 registered and 1 ELECTRIC missing. Standstill verification passed (verified_stop=true), 0 recoveries, 0 error 102, 0 TF extrapolation logs, 0 health anomalies. There was 1 sweep failure: the small arc at one wall point was rejected by Spin with collision 703 and skipped as `sweep_failed`, without using up a recovery. |

loop_02 wall statistics (summary.json):

| Sent | Arrived | Rejected (reason) | Total wall length | Seen | Abandoned | Remaining when the budget ended |
|---:|---:|---|---:|---:|---:|---:|
| 10 | 9 | 1 (sweep_failed) | 69.4 m | 25.2 m | 2.1 m | 42.1 m |

When time ran out, 42.1 m of wall had been neither seen nor abandoned; the budget was not changed. The 10th wall point had been sent but not reached when time ran out.

Online evidence for each fix (`*_fix2.json`, `*_analysis.json`, `fix2_checks.py`):

| Fix | Online this round | Online in the previous round (motionfix) |
|---|---|---|
| 1 Revisit displacement | Triggered 2 times (once each in loop_01 and loop_02); the planned displacement was 0.45 m both times, actual 0.428 m and 0.469 m, 1.91 m and 1.52 m from the sign on arrival, with no insufficient displacement. Both times were the same situation: the alignment and offset retry for one ELECTRIC sign (the 3rd and 4th attempts) still did not confirm at the revisit point, and it was ignored after reaching the cap of 4. 2 more `sign_attempt_limit` rejections followed, while the other ELECTRIC sign of the same class was registered normally. The repositioning worked, but did not lead to recognition success. | Planned 0.20 m, actually moved only 7.8 mm |
| 2 Wall viewpoint selection | loop_02 called it 10 times, 2.0–2.4 s each (once 0.03 s when the map was unchanged), 43–53 candidates, 0 timeouts, 0 empty results, 0 planner rejections. The 10 selections took about 20 s in total. loop_01 also called it 6 times before the interruption, 2.7–2.9 s each. | 6.9–8.2 s each, 75.6 s for 10 calls |
| 3 Turn compensation | Error when confirmation started after alignment: branch 2.0, −1.8°; loop_01 −0.8 to 1.4° (6 times); loop_02 −1.8, −1.4°. Offset retries stopped 9.1–9.9° from the alignment direction (target 8°, 6 times). All 9 wall arrivals in loop_02 needed start restoration; median arrival error 12.0°, and after restoration the median error when the small arc started was 2.2°, max 2.5°. | −5.0 to −5.9° after alignment; retry 13.7°; median small-arc start error 5.8°, max 7.3° |
| 4 Revisit slot log | Both revisits got the slot `C_ELECTRIC_2`, so it was not triggered; **not validated online** | — |

- Integrating `/cmd_vel`, Spin still turns about 6° beyond the shortened command (turns and small arcs in the 3 valid runs, range 3.7–7.5°; excluding the one rejected with 703). The 5° compensation therefore leaves a residual of about 1–2°, and alignments all slightly overshoot the target along the turning direction. Small commands of 3.4–5.5° also overshoot by about 6°, suggesting the overshoot is close to a constant. The default was not changed; whether to change it to 6° is to be confirmed.
- During Spin the maximum commanded angular velocity and wheel odometry were both 0.500 rad/s, and `spin_actual_params.log` shows max 0.5 / min 0.4. Commands during navigation reached 0.95 rad/s, from the Nav2 controller's own parameters, outside the scope of this round's changes.
- Opening sweep: branch_02 and loop_02 were both interrupted by finding EXIT, and after confirmation did a full re-sweep (360.7°, 360.8°).
- Offline ground-truth evaluation (for evaluation only): loop_02 has 4/6 signs with a valid view. The horizontal errors of the 5 registered signs are 1.5–11.3 cm; the largest is C_ELECTRIC_1, seen from 1.86 m away at 27° off frontal.
- Compared with the previous round's `motionfix_loop_01` (6/6, ended at 559.8 s): this time one fewer sign was registered, and the run ended at the time budget. Detection results differed between the two runs and seeds were not controlled, so this is not a controlled comparison and cannot be attributed to this round's fixes. The ELECTRIC sign that could never be confirmed took about 57 s in total: alignment and retries at the first stop took 22.6 s (293.6–316.2 s), and the revisit from request to the end of the last confirmation took 34.2 s (350.8–385.0 s).

## Not yet done

- Online validation of fix 4 (needs a revisit that happens not to get a slot).
- Each scene has only one complete valid run, so no success rate can be given. Recognition-related results need retesting after switching to ArUco.
- Whether to raise the overshoot compensation from 5° to 6°, and whether the revisit distance (1.5–1.9 m from the sign on arrival this time) suits ArUco, are to be confirmed.
