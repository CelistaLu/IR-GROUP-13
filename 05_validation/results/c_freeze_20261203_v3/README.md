# C-side freeze manifest, version 3 (2026-12-03)

On the evening of 12-03, C changed the sign confirmation rules once more, so it froze again according to the convention: a separate manifest is generated for the new commit and put in a new directory. The first two versions, [c_freeze_20261203](../c_freeze_20261203/README.md) (`ab5b10d`) and [c_freeze_20261203_v2](../c_freeze_20261203_v2/README.md) (`df89566`), stay unchanged.

**From now on, formal runs are all checked against the manifest in this directory.** Runs made with `ab5b10d` and runs made with `df89566` each form their own separate batch and are not mixed with runs of this version in statistics.

All results come from Gazebo simulation, not a physical robot.

## What changed compared with version 2

Code commit `25c3d6f`. The changes are only in C's confirmation step and the stagnation timer; the exploration strategy and other parameters are unchanged:

1. **Far confirmations get their own count** (new parameter `sign.max_far_attempts` = 4). A confirmation started when the robot is more than 2.5 m from the sign counts as a far confirmation. Each sign has its own 4 far confirmations, which do not use the 4 near ones. Once the far attempts are used up, far candidates do not cause a stop and trigger again after the robot gets closer; once the 4 near attempts are used up, the sign is abandoned for the run.
   - Version 2 never confirmed beyond 2.5 m. In the 6 blocked runs D made with `ab5b10d` on 12-03, one ELECTRIC could only be seen from 3.9–4.8 m away in 4 of the runs; confirmations started beyond 2.5 m succeeded 10 times out of 23.
   - Replaying the confirmation records of those 8 runs by D (6 blocked, 2 branch): version 2's rules would lose 10 of the 32 registrations, while version 3 keeps all 32. The replay assumes the routes are unchanged and is only an estimate.
2. **On a revisit, the point along the line of sight is placed within 2.5 m first** (at most 2.25 m from the sign, leaving room for Nav2's arrival tolerance), and a further point is used only if none of these can be reached.
   - Reason: in loop Proposed in the first trial round of version 3, the revisit point of one ELECTRIC was beyond 2.5 m, so even on reaching the revisit point only a far confirmation was possible.
3. **Time stopped for signs is not counted by the 120 s stagnation timer**. There is no new parameter; `summary.json` gains `sign_stop_s`, which records this time. A stop means waiting to settle, turning towards the sign and confirming, excluding the initial turn of a wall re-look.
   - Reason: after far attempts got their own count, a hard-to-confirm sign may need up to 8 stops, each about 10 s. In `v3r_blocked_baseline_01` in the second trial round, one ELECTRIC failed confirmation 6 times in a row (4 far, 2 near), taking 69 s of the 120 s no-progress time, and the mission ended at 283 s with `persistent_stagnation`.

The 2.5 m range threshold, the 60° angle gate and square-on revisits are the same as in version 2. Details are in §4.1 and §4.2 of the branch README and §4.1 and §5.4 of the [strategy brief](../b_d_strategy_brief_20261203/README.md).

Compared item by item with the version 2 manifest, only these differ:

| Item | Version 2 | This version |
|---|---|---|
| C code | `df89566` | `25c3d6f`: 7 of the 67 `.py` files in `03_src` differ (3 feature files, the node, 3 test files) |
| Parameters shared by both strategies | 99 | 100, adding `sign.max_far_attempts`; all other values unchanged |
| Reference runs | `final_branch_proposed_01`, `final_branch_baseline_01` | `v3f_branch_proposed_01`, `v3f_branch_baseline_01` |

Teammate versions (B `60116ee`, A continuous detector `18ed6ef`, A single-sign detector `6306b80`), run options, `mission.yaml`, the hashes of the scene manifest and SLAM configuration, the SLAM values actually in effect, and the 6 Proposed-only parameters are all the same as in version 2.

## What is frozen

| Item | Frozen value | How to check |
|---|---|---|
| C code | Commit `25c3d6f`; SHA256 of all 67 `.py` files under `03_src` | Compared one by one with `mission_source_sha256` in each run's `test_context.json` |
| Mission parameter file | SHA256 of `mission.yaml` | Manifest field `mission_yaml_sha256` |
| Mission parameters actually loaded | 100 parameters shared by both strategies, plus 6 `proposed.*` parameters only Proposed has | Compared item by item with `parameters` in each run's `run_context.json` |
| Parameters that differ per run | `run_id`, `scene`, `strategy`, `output_root`, `scenarios_file` (local path), `slam_params_file` (must be empty) | Only checked for valid values |
| Run options | `--test search`, continuous detector `18ed6ef`, `class_position`, wall re-look enabled, Spin speed limit 0.5 rad/s, no `--slam-params-file` | Read from `test_context.json` |
| Teammate versions | B `60116ee`, A continuous detector `18ed6ef`, A single-sign detector `6306b80` | `teammate_source_versions` |
| Contents of the scene manifest and SLAM configuration | SHA256 of `scenarios.yaml` and B's `slam.yaml` (S1) | Hashes recorded in `run_context.json` |
| SLAM values actually in effect | 5 loop-closure parameters and 2 minimum-movement thresholds | Read from `slam_actual_params.json` (requires `--record-slam-inputs`) |

**Source of the manifest:** git commit `25c3d6f` itself, and the two branch runs made with this commit on 12-03: `v3f_branch_baseline_01` and `v3f_branch_proposed_01`. The 67 source hashes of both runs match `25c3d6f` exactly, and the shared parameters of both strategies are identical item by item.

## Files

- [c_freeze_manifest.json](c_freeze_manifest.json): the freeze manifest.
- [check_c_freeze.py](check_c_freeze.py): per-run check script, identical to the first two versions, using only the Python standard library. It reads the manifest in the same directory by default.
- [build_manifest.py](build_manifest.py): the script that generated the manifest, showing how it was produced. Do not regenerate it during the formal experiments.
- [reference_run_checks.txt](reference_run_checks.txt): check output for the 6 reference runs and 2 counterexamples.

## How to check each run

First update C's code to `25c3d6f` and rebuild `g13_mission`. Then run from the root of the C clone:

```bash
python3 05_validation/results/c_freeze_20261203_v3/check_c_freeze.py \
  --log /path/to/d_runs/<run_id> --results results/<run_id>
```

- A last line of `RESULT PASS` with exit code 0 means the run used the code, parameters and run options frozen in this version.
- `FAIL` lists exactly which file, parameter or option does not match. Do not merge such a run into the formal results; please send the output to C.
- `WARN` means the run did not use `--record-slam-inputs`, so the SLAM values actually in effect were not checked; all other items are checked as usual.
- When updating from version 2, if the code was not updated or not rebuilt, it reports 7 differing source hashes and the missing parameter `sign.max_far_attempts`.

## Tests done

| Test | Result |
|---|---|
| 6 reference runs (branch, loop, blocked, each Baseline and Proposed) | All PASS |
| Version 2's reference run `final_branch_baseline_01` (`df89566`) | FAIL, 8 items in total: 7 source files differ, `sign.max_far_attempts` missing |
| The trial run before the stagnation timer change, `v3r_blocked_baseline_01` | FAIL, 3 items in total: 3 source files differ |
| Unit and node tests | mission_control 133, target_register 17 and node 107 all pass; 3 of the 67 frontiers tests are existing errors (`test_layout_evaluation` cannot find the xacro under A's old path), unrelated to this change |

## Results of the 6 reference runs

Each condition ran only 1 run, which only shows that the new version runs to completion normally; it cannot be taken as a statistical conclusion.

| Run | Scene / strategy | End reason | Time (simulation) | Registered | Confirmations | Stopped for signs |
|---|---|---|---|---|---|---|
| `v3f_branch_baseline_01` | branch / Baseline | All registered | 95 s | 3/3 | 6, 3 failed | 45 s |
| `v3f_branch_proposed_01` | branch / Proposed | All registered | 145 s | 3/3 | 7, 4 failed | 55 s |
| `v3f_loop_baseline_01` | loop / Baseline | All registered | 446 s | 6/6 | 10, 4 failed | 68 s |
| `v3f_loop_proposed_01` | loop / Proposed | All registered | 322 s | 6/6 | 7, 1 failed | 33 s |
| `v3f_blocked_baseline_01` | blocked / Baseline | 600 s budget reached | 602 s | 5/6, missing `C_VALVE_2` | 10, 5 failed | 78 s |
| `v3f_blocked_proposed_01` | blocked / Proposed | 600 s budget reached | 602 s | 5/6, missing `C_VALVE_2` | 5, no failures | 17 s |

- **Both blocked runs are missing `loop_sign_valve_02`.** C checked earlier that this sign cannot be seen from any reachable position in the blocked scene. Both runs registered the other VALVE (`valve_03`).
- **The cost of far confirmations is larger position error.** The 6 runs started 29 far confirmations in total, 12 of which succeeded; 12 of the 28 registered signs came from far confirmations.
  - Signs registered by far confirmation are on average 0.17 m from ground truth (sign-face centre, transformed to map coordinates using the spawn pose), with a maximum of 0.36 m (`electric_04` in loop Baseline, confirmed at 5.8 m).
  - The 16 signs registered by near confirmation average 0.03 m, with a maximum of 0.12 m. The 4 reference runs of version 2 were all near confirmations, with a maximum of about 0.10 m.
  - This is only C's rough calculation; the evaluators' formal scoring is authoritative. C does not currently know the scoring's requirement on position error.
- **Stagnation:** the longest no-progress stretch across the 6 runs was 79 s (the last 79 s of blocked Baseline, with no confirmation during it). Even under the algorithm before the change (with confirmation time counted), all are within 120 s.
- **Candidates blocked after far attempts were used up:** branch Baseline 1, branch Proposed 25, loop Baseline 2, blocked Baseline 8, none of which caused a stop. The angle gate triggered only in loop Baseline, 2 times (ELECTRIC, 68–73°).
- **Revisits:** loop Baseline and blocked Baseline each scheduled 1 revisit, both for `electric_05`. Both times confirmation succeeded on the way to the revisit point, when the robot was 2.3 m from the sign.
- Version 2's loop Baseline run was still missing `electric_05` at 600 s, while this version under the same condition registered everything in 446 s. Each condition has only 1 run, so no conclusion can be drawn from this.

## If something must change mid-way

1. Generate a separate new freeze manifest for the modified commit and put it in a new directory.
2. Record runs before and after the change as different batches, and do not mix them in statistics.

The manifest in this directory stays unchanged.
