# C-side Freeze Manifest, Version 4 (2026-12-03)

The version 4 code commit is `4749fd1`, superseding version 3 `25c3d6f`. This version was validated in ROS 2 Jazzy and Gazebo simulation. New runs are checked against the manifest in this directory. Historical runs are counted separately in three batches. [Version 1 `ab5b10d`](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/c_freeze_20261203/README_CN.md) · [Version 2 `df89566`](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/c_freeze_20261203_v2/README_CN.md) · [Version 3 `25c3d6f`](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/c_freeze_20261203_v3/README_CN.md)

## What changed compared with version 3

**Correction.** In the version 3 freeze notes and the version 3 notes for D, C described the scoring requirement for position error as still unclear. On 12-03 the group made it explicit: **the primary result is the number of same-class, one-to-one matches with 3D position error ≤10 cm, reported together with the number of matches within ≤25 cm and the number of runtime registrations**. Each tolerance is paired separately. A registration outside the tolerance counts as a false positive, and the corresponding unmatched true sign counts as a false negative. [Scoring rules §8.1](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/b_d_strategy_brief_20261203/README_CN.md?plain=1#L255-L264)

Runs by C locally and by D using `ab5b10d` produced 188 registrations in total. Grouped by the horizontal distance from the robot base to the sign when confirmation started, 93% of the ≤2.5 m group met the 10 cm requirement (median error 0.03 m), while the 2.5–3.5 m, 3.5–4.5 m and >4.5 m groups reached only 39%, 30% and 22% respectively. The median errors of the far groups are 0.14–0.17 m, and 78%–100% still pass under the 25 cm tolerance. In D's six blocked runs, `loop_sign_electric_04` could only be seen from far away in about four runs.

1. **Hold far successes as provisional.** After a confirmation started at >2.5 m succeeds, the sign's position, image evidence and confirmation time are stored, and later far sightings of it are skipped. At far range only failures consume the budget; the near attempts are kept.
2. **Active revisit, near registration first.** Provisional signs enter a revisit queue. A reachable viewpoint square-on to the sign is preferred, and every goal point chosen for a provisional sign is ≤2.25 m from the sign, leaving 0.25 m of arrival tolerance for navigation (Nav2). If the sign is later confirmed successfully from ≤2.5 m, it is registered with the near result, and the provisional entry is discarded once that registration is accepted. The angle threshold remains 60°.
3. **Fallback registration at the end.** While any provisional entry remains, the run cannot finish early as "all registered". After frontiers, revisits and other candidates are used up, the existing exploration-exhausted and recheck rules apply. For budget expiry, exploration exhaustion, stagnation or any other end reason, the original verdict is kept first, then provisional results not yet registered at near range are processed, and finally the result files are written. The cost is that some runs spend longer looking for a near viewpoint.
4. **Two behaviour adjustments (no new parameters).** After stopping, the distance is re-evaluated from the pose at that moment: if a sign triggered as near is already beyond 2.5 m at standstill, and the far attempts are used up or a provisional entry already exists, this confirmation is abandoned without consuming an attempt (transition reason `confirmation_range_unavailable`); version 3 counted this as one near attempt. The 60° incidence angle is also checked on arrival at a revisit point (`revisit_arrival`, reason `sign_too_oblique`); version 3 did not check the angle on arrival at a revisit point.

| Item | Version 3 | Version 4 |
|---|---|---|
| C code | `25c3d6f` | `4749fd1`; 68 Python files under `03_src` are included in the hash check |
| Far/near budget | 4 each; registered as soon as a far confirmation succeeds | 4 each; first far success held as provisional, near registration preferred, fallback before the end if needed |
| Square-on revisit and stagnation timer | Square-on revisit first; sign stops deducted from the 120 s stagnation timer | Both rules kept; revisits for provisional signs only choose near points |
| Parameter reference runs for the manifest | `v3f_branch_baseline_01`, `v3f_branch_proposed_01` | `v4_branch_baseline_01`, `v4_branch_proposed_01` |

**Version 4 keeps the version 3 parameter values.** Provisional holding, near-first registration and end-of-run fallback are fixed behaviours with no new parameters. [Strategy brief §5.4](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/b_d_strategy_brief_20261203/README_CN.md?plain=1#L181-L196) · [§7](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/b_d_strategy_brief_20261203/README_CN.md?plain=1#L217-L252) · [C branch README §4.1–4.2](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/README.md?plain=1#L80-L134)

## What is frozen

| Item | Frozen value | How to check |
|---|---|---|
| C code | All Python sources and tests under `03_src` in `4749fd1` | Compare the manifest file by file against `mission_source_sha256` in `test_context.json` |
| Mission parameter file | SHA256 of `mission.yaml` | `mission_yaml_sha256` in the manifest |
| Actual mission parameters | 100 fixed shared items, plus 6 more for Proposed | Check each item of `parameters` in `run_context.json` |
| Per-run parameters | `run_id`, `scene`, `strategy`, `output_root`, `scenarios_file`, `slam_params_file` (must be empty) | Check against the manifest |
| Launch options | `--test search`, continuous detector, `class_position`, wall-view re-look enabled, Spin speed limit 0.5 rad/s, no `--slam-params-file` | Check `test_context.json` |
| Teammate versions | B `60116ee`, A continuous detector `18ed6ef`, A single-sign detector `6306b80` | Check `teammate_source_versions` |
| Scenario list and simultaneous localisation and mapping (SLAM) | SHA256 of `scenarios.yaml` and of B's S1 `slam.yaml`, 5 loop-closure parameters and 2 minimum-movement thresholds | Check `run_context.json` and `slam_actual_params.json`; use `--record-slam-inputs` when recording |

The manifest was generated from code commit `4749fd1` and the measured parameters of the two version 4 branch runs. Baseline records 106 mission parameters per run, and Proposed records 112.

## Files

- [Freeze manifest](c_freeze_manifest.json)
- [Per-run check script](check_c_freeze.py). Its default checks the original v4 source hashes in the adjacent manifest. New runs from this checkout use `--submission` to select the [packaging hashes](submission_source_changes.json). Both profiles check the same mission parameters and run options.
- [Manifest generation script](build_manifest.py). It rebuilds the original freeze from the packaged [reference runs](reference_runs/) and configuration. Use `--output /tmp/c_freeze_manifest.json` to compare a regenerated copy.
- [Check output for the reference runs and the counterexample](reference_run_checks.txt)

## How to check each run

From the submission repository root, check a new run using the same ID passed to `tools/run.sh`. The example assumes the ID from the [root README](../../../README.md).

```bash
python3 05_validation/results/c_freeze_20261203_v4/check_c_freeze.py \
  --submission --log live_logs/example_branch_01 --results results/example_branch_01
```

`RESULT PASS` with exit code 0 means the run passed the frozen-configuration check. `FAIL` lists the differences, which can be used to work out which batch the run belongs to. If SLAM inputs were not recorded, a `WARN` appears, meaning there is no basis for checking the actual SLAM parameters. The freeze check and target-accuracy scoring are two independent steps.

## Tests performed

| Check | Actual result |
|---|---|
| Six version 4 reference runs: Baseline and Proposed for each of branch / loop / blocked | All 6 runs `RESULT PASS`, exit code 0 |
| Version 3 reference run as a counterexample | `v3f_branch_baseline_01`: `RESULT FAIL (13)`, exit code 1 (12 source files differ, 1 newly added test file missing) |
| State machine, frontier, target register and node tests (WSL) | mission_control 138/138, frontiers 65/68 (the 3 are pre-existing `test_layout_evaluation` errors unrelated to this change), target_register 17/17, ros/g13_mission/tests 111/111 |

## Results of the six reference runs

One run was done for each scene and strategy combination; the figures below are C's rough simulation estimates. For each tolerance, signs are paired separately by same-class, one-to-one 3D distance: first maximise the number of matches, then take the pairing with the smallest total distance. Ground truth is the sign face centre (the model origin moved 1 cm forward along yaw), with the spawn pose subtracted from world coordinates and 0.01 m subtracted from z. blocked uses the loop ground truth.

| Run | End reason | Sim time (s) | Registrations | ≤10 cm matches | ≤25 cm matches | Fallback registrations | Sign stops (s) | Longest no-progress, incl. stops (s) | Longest no-progress, excl. stops (s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `v4_branch_baseline_01` | All registered | 152.2 | 3 | 3 | 3 | 0 | 35.0 | 35.6 | 30.2 |
| `v4_branch_proposed_01` | All registered | 135.6 | 3 | 3 | 3 | 0 | 55.8 | 43.4 | 19.4 |
| `v4_loop_baseline_01` | All registered | 440.4 | 6 | 6 | 6 | 0 | 115.0 | 69.2 | 36.2 |
| `v4_loop_proposed_01` | All registered | 370.4 | 6 | 4 | 6 | 0 | 33.8 | 34.6 | 30.0 |
| `v4_blocked_baseline_01` | Budget reached | 601.4 | 4 | 3 | 4 | 0 | 28.2 | 70.6 | 70.6 |
| `v4_blocked_proposed_01` | Budget reached | 601.6 | 5 | 3 | 4 | 0 | 96.0 | 78.4 | 56.2 |
| **Total** | | | **27** | **22** | **26** | **0** | | | |

| Batch (1 run per condition) | branch + loop (4 runs): registrations / ≤10 cm / ≤25 cm | branch + loop time (s) | blocked (2 runs): registrations / ≤10 cm / ≤25 cm | Total: registrations / ≤10 cm / ≤25 cm |
|---|---|---|---|---|
| Version 2 `final_*` (`df89566`, never confirms at far range) | 17 / 16 / 17 | 267, 175, 601 (budget reached), 547 | Not run by C | 17 / 16 / 17 |
| Version 3 `v3f_*` (`25c3d6f`, registered as soon as a far confirmation succeeds) | 18 / 12 / 16 | 95, 145, 446, 322 | 10 / 5 / 10 | 28 / 17 / 26 |
| Version 4 `v4_*` (`4749fd1`, far used only as fallback) | 18 / 16 / 18 | 152, 136, 440, 370 | 9 / 6 / 8 | 27 / 22 / 26 |

Times are, in order, branch Baseline, branch Proposed, loop Baseline, loop Proposed. The three versions differ in scene composition and number of runs, each condition has only 1 run, and the routes differ greatly, so this table only indicates trends and cannot be taken as a statistical conclusion about which strategy or version is better.

The six version 3 runs `v3f_*` produced 28 registrations: 17/28 within ≤10 cm and 26/28 within ≤25 cm. Of the 11 registrations beyond 10 cm, 10 came from far range. In the four version 2 runs `final_*`, 16/17 were within ≤10 cm. The denominator is the number of registrations in the corresponding batch. Each condition has only one run, and sample sizes and scene composition also differ, so which strategy is better must be assessed by the formal batch experiments.

**C's observations on the six runs (simulation, C's rough estimates):**

- **Every provisional sign was reconfirmed at near range.** The six runs had 10 provisional holds in total (confirmation distances 2.51–7.00 m), and all 10 were later replaced by near registrations; `far_fallback_count` is 0 in all six runs. The fallback registration path has not yet been exercised in simulation and is currently covered only by unit tests and node tests (writing to `targets.json` and `summary.json`, and coordinate correction on localisation jumps).
- **Replacement works.** Only 2 of these 10 provisional positions were within 10 cm (0.05 m and 0.10 m); the rest were 0.15–0.30 m. After replacement by near results, 7 were within 10 cm. For example, blocked's `electric_04` had an error of 0.30 m when held provisionally from 7.0 m away, and 0.06 m after near registration.
- **Near range does not guarantee 10 cm either.** All 27 registrations came from near confirmations (confirmation distances 1.18–2.48 m), and 5 of them exceeded 10 cm (0.107–0.254 m). Only `electric_04` in `v4_blocked_proposed_01` exceeded 25 cm: registered at near range from 2.12 m with an error of 0.254 m, while the same sign also had an error of 0.264 m when held provisionally from 2.60 m. C suspects this is more likely an offset in this run's map in that area than an effect of confirmation distance, but has not verified it further.
- **The cost is a longer time in some runs.** With only a provisional entry and no near registration, the mission does not end early as "all registered". In `v4_branch_baseline_01`, ELECTRIC was held provisionally at 63 s from 4.8 m away and only registered at near range at 153 s, about 58 s more than version 3 under the same condition; loop Proposed took about 49 s more.
- **blocked Baseline registered only 4/6, missing `valve_03` compared with version 3.** The robot first saw this sign only at 594 s, and the budget ran out at 598 s as confirmation started. The two runs' routes diverged from the first two frontier points, and frontier selection does not read registration or provisional state, so this is mainly simulation randomness: in D's six blocked runs this sign was registered at 107–601 s, and version 3's `v3_blocked_proposed_01` also missed it. However, this run spent about 50 s at 340–390 s revisiting a provisional sign, which may also have contributed. With 1 run per condition, the two causes cannot be told apart.
- **No stagnation, fault recovery or localisation jumps.** The longest no-progress time including stops was 78.4 s, and no more than 70.6 s after deducting stops, both within 120 s. On all three revisit arrivals, the sign had already been registered at near range on the way. Neither behaviour adjustment (abandoning when the distance is over the limit after stopping, checking the incidence angle on revisit arrival) was triggered in the six runs.

**The observable ceiling for blocked is 5/6, and every run uses the full 600 s simulation budget.** The barrier `blocked_north_branch` at (0, 4.05) m, 2.56 m wide and 0.9 m tall, hides `loop_sign_valve_02` in the north branch. None of the 16 existing blocked runs by C and D (including the two version 4 runs) detected it. Compare blocked runs by registration count and by the per-sign `first_confirmed_at` in `targets.json`; to compare elapsed time across runs, subtract `summary.json.start_sim_time`. Total time reflects the 600 s budget.

## Log fields

- In `targets.json`, `confirm_source` of each registration is `near` or `far_fallback`. `confirm_distance_m` is the horizontal distance from the robot base to the estimated sign position when that confirmation started. Fallback registrations keep the original confirmation time `first_confirmed_at`, the image references and the valid frame count. When a localisation jump occurs, coordinates are transformed into the map frame in effect at registration time, following the localisation guard rules.
- In `summary.json`, `provisional_count` and `provisional_ids` are the number and IDs of signs ever held provisionally, and `far_fallback_count` and `far_fallback_ids` are the number and IDs actually registered as fallback. `core_completed` and `core_termination_reason` still reflect the end verdict made during the run; the final registration total can increase because of fallback registrations. `sign_stop_s` records the deducted sign-stop time in simulation seconds.
- `nav_goals.jsonl` records the three kinds of events as `provisional_stored`, `provisional_discarded` and `far_fallback_registered`. The action lists (`actions`) in `transitions.jsonl` contain `STORE_PROVISIONAL`, `DISCARD_PROVISIONAL`, and `SUBMIT_REGISTRATION` with `confirm_source=far_fallback`, respectively.
- **Known log detail.** The existing `attempt` field in `START_CONFIRM` means the number of near attempts used, so before any near confirmation has been made, `attempt` of a far window shows 0. For far confirmations, look at `far` and `far_attempts`.

## If changes are needed mid-way

Changed code uses a new commit and a new freeze directory. Formal runs are counted in batches by their respective freeze versions.
