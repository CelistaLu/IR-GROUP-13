# C-side freeze manifest, version 2 (2026-12-03)

On the evening of 12-03, C changed the sign confirmation rules, so it re-froze according to the convention of the previous manifest: a separate manifest is generated for the new commit and put in a new directory. The previous version [c_freeze_20261203](../c_freeze_20261203/README.md) (`ab5b10d`) stays unchanged.

**From now on, formal runs are all checked against the manifest in this directory.** Runs made with `ab5b10d` form a separate batch and are not mixed with runs of the new version in statistics.

All results come from Gazebo simulation, not a physical robot.

## What changed compared with the previous version

Code commit `df89566`; the changes are only in C's confirmation step, and the exploration strategy and other parameters are unchanged:

1. **Confirmation range gate** (new parameter `sign.max_confirm_range_m` = 2.5 m). Candidates more than 2.5 m from the robot do not cause a stop and do not use a confirmation attempt; they trigger again after the robot gets closer. Reason: in both branch runs D made on 12-03, ELECTRIC was seen from 4.1–5.4 m away, all 4 confirmation attempts were used up in the first 131 s, and it could no longer be confirmed even after getting closer.
2. **Confirmation angle gate** (new parameter `sign.max_confirm_incidence_deg` = 60°). The sign face orientation is fitted from the mapped wall behind the sign. Candidates where the camera deviates more than 60° from the sign face normal do not cause a stop and do not use a confirmation attempt; they are recorded as pending revisit. Reason: within 2.5 m of the camera, confirmations started beyond 60° succeeded only 4 times out of 30; within 60°, 137 out of 185 succeeded.
3. **Revisits go square-on to the sign first** (0°, ±20°, ±40° from the sign face normal, about 1.3 m or 1.6 m from the sign). When no single wall surface can be found, it still moves along the line of sight as before. Reason: in loop, one ELECTRIC kept failing confirmation at an oblique 73–76°, and the original revisit moved along the same line of sight, so the angle did not change.

Details are in §4.1 and §4.2 of the branch README and §5.4 of the [strategy brief](../b_d_strategy_brief_20261203/README.md).

Compared item by item with the previous manifest, only these differ:

| Item | Previous version | This version |
|---|---|---|
| C code | `ab5b10d` | `df89566`: 9 of the 67 `.py` files in `03_src` differ (3 feature files, 1 state machine call, 5 test files) |
| Parameters shared by both strategies | 97 | 99, adding the 2 gate parameters above; all other values unchanged |
| Reference runs | `bpin60116ee_branch_proposed_01`, `dryrun_branch_baseline_01` | `final_branch_proposed_01`, `final_branch_baseline_01` |

Teammate versions (B `60116ee`, A continuous detector `18ed6ef`, A single-sign detector `6306b80`), run options, `mission.yaml`, the hashes of the scene manifest and SLAM configuration, the SLAM values actually in effect, and the 6 Proposed-only parameters are all the same as in the previous version.

## What is frozen

| Item | Frozen value | How to check |
|---|---|---|
| C code | Commit `df89566`; SHA256 of all 67 `.py` files under `03_src` | Compared one by one with `mission_source_sha256` in each run's `test_context.json` |
| Mission parameter file | SHA256 of `mission.yaml` | Manifest field `mission_yaml_sha256` |
| Mission parameters actually loaded | 99 parameters shared by both strategies, plus 6 `proposed.*` parameters only Proposed has | Compared item by item with `parameters` in each run's `run_context.json` |
| Parameters that differ per run | `run_id`, `scene`, `strategy`, `output_root`, `scenarios_file` (local path), `slam_params_file` (must be empty) | Only checked for valid values |
| Run options | `--test search`, continuous detector `18ed6ef`, `class_position`, wall re-look enabled, Spin speed limit 0.5 rad/s, no `--slam-params-file` | Read from `test_context.json` |
| Teammate versions | B `60116ee`, A continuous detector `18ed6ef`, A single-sign detector `6306b80` | `teammate_source_versions` |
| Contents of the scene manifest and SLAM configuration | SHA256 of `scenarios.yaml` and B's `slam.yaml` (S1) | Hashes recorded in `run_context.json` |
| SLAM values actually in effect | 5 loop-closure parameters and 2 minimum-movement thresholds | Read from `slam_actual_params.json` (requires `--record-slam-inputs`) |

**Source of the manifest:** git commit `df89566` itself, and the two branch runs made with this commit on 12-03: `final_branch_baseline_01` and `final_branch_proposed_01`. The 67 source hashes of both runs match `df89566` exactly, and the shared parameters of both strategies are identical item by item.

## Files

- [c_freeze_manifest.json](c_freeze_manifest.json): the freeze manifest.
- [check_c_freeze.py](check_c_freeze.py): per-run check script, identical to the previous version, using only the Python standard library. It reads the manifest in the same directory by default.
- [build_manifest.py](build_manifest.py): the script that generated the manifest, showing how it was produced. Do not regenerate it during the formal experiments.
- [reference_run_checks.txt](reference_run_checks.txt): check output for the 4 reference runs.

## How to check each run

First update C's code to `df89566` and rebuild `g13_mission`. Then run from the root of the C clone:

```bash
python3 05_validation/results/c_freeze_20261203_v2/check_c_freeze.py \
  --log /path/to/d_runs/<run_id> --results results/<run_id>
```

- A last line of `RESULT PASS` with exit code 0 means the run used the code, parameters and run options frozen in this version.
- `FAIL` lists exactly which file, parameter or option does not match. Do not merge such a run into the formal results; please send the output to C.
- `WARN` means the run did not use `--record-slam-inputs`, so the SLAM values actually in effect were not checked; all other items are checked as usual.
- If the code was not updated or not rebuilt, it reports 9 differing source hashes and 2 missing gate parameters.

## Tests done

| Test | Result |
|---|---|
| 4 reference runs (branch, loop, each Baseline and Proposed) | All PASS |
| The previous version's reference run `dryrun_branch_baseline_01` (`ab5b10d`) | FAIL, 11 items in total: 9 source files differ, 2 gate parameters missing |
| The 12-03 intermediate version with only the range gate, `gate_branch_proposed_01` | FAIL, 8 items in total: 7 source files differ, angle gate parameter missing |
| Unit and node tests | mission_control 128, target_register 17 and node 107 all pass; 3 of the 65 frontiers tests are existing errors (`test_layout_evaluation` cannot find the xacro under A's old path), unrelated to this change |

## Results of the 4 reference runs

Each condition ran only 1 run, which only shows that the new version runs to completion normally; it cannot be taken as a statistical conclusion.

| Run | Scene / strategy | End reason | Time (simulation) | Registered | Confirmations |
|---|---|---|---|---|---|
| `final_branch_baseline_01` | branch / Baseline | All registered | 267 s | 3/3 | 3, no failures |
| `final_branch_proposed_01` | branch / Proposed | All registered | 175 s | 3/3 | 3, no failures |
| `final_loop_baseline_01` | loop / Baseline | 600 s budget reached | 601 s | 5/6, missing `C_ELECTRIC_2` | 6, 1 failure (VALVE, registered after revisit) |
| `final_loop_proposed_01` | loop / Proposed | All registered | 547 s | 6/6 | 6, no failures |

- The maximum distance between registered signs and ground truth (sign-face centre, transformed to map coordinates using the spawn pose) is about 0.10 m (an ELECTRIC in loop Proposed); in both branch runs it is no more than 0.03 m. This is only C's rough calculation; the evaluators' formal scoring is authoritative.
- The range gate blocked 68–109 too-distant candidates per run, none of which caused a stop or used a confirmation attempt. The angle gate triggered only once, in loop Proposed (EXIT, 61°).
- **What loop Baseline missed is `loop_sign_electric_05`.** This run saw it only once each at 4.2 m and 7.5 m, both blocked by the range gate; at its closest (0.9 m) the angle was 73°, and A published no detection. So this sign neither failed confirmation nor was recorded as pending revisit; and by the end of the 600 s budget the frontiers were not fully explored, so a revisit would not have come up anyway. In a run under the same condition before the change (the intermediate version `ab5b10d` plus square-on revisit), neither ELECTRIC was registered.
- Known limitation: if a sign is only ever seen beyond 2.5 m during the whole run, it can only be approached through wall re-looks or later routes; the range gate itself does not schedule a revisit.

## If something must change mid-way

1. Generate a separate new freeze manifest for the modified commit and put it in a new directory.
2. Record runs before and after the change as different batches, and do not mix them in statistics.

The manifest in this directory stays unchanged.
