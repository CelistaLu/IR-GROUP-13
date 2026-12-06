# C-side freeze manifest (2026-12-03)

During the formal experiments, C freezes the following: code version, mission parameters, run options, and the teammate versions C pins in the integration. What the evaluators freeze (scorer, tolerance, alignment file, ground-truth reference point) is in section 8 of the [strategy brief](../b_d_strategy_brief_20261203/README.md).

This directory changes no code or parameters; it only records the currently pinned versions and provides a tool for checking each run.

## What is frozen

| Item | Frozen value | How to check |
|---|---|---|
| C code | Commit `ab5b10d`; SHA256 of all 67 `.py` files under `03_src` | Compared one by one with `mission_source_sha256` in each run's `test_context.json` |
| Mission parameter file | SHA256 of `mission.yaml` | Manifest field `mission_yaml_sha256` |
| Mission parameters actually loaded | 97 parameters shared by both strategies, plus 6 `proposed.*` parameters only Proposed has | Compared item by item with `parameters` in each run's `run_context.json` |
| Parameters that differ per run | `run_id`, `scene`, `strategy`, `output_root`, `scenarios_file` (local path), `slam_params_file` (must be empty) | Only checked for valid values |
| Run options | `--test search`, continuous detector `18ed6ef`, `class_position`, wall re-look enabled, Spin speed limit 0.5 rad/s, no `--slam-params-file` | Read from `test_context.json` |
| Teammate versions | B `60116ee`, A continuous detector `18ed6ef`, A single-sign detector `6306b80` | `teammate_source_versions` |
| Contents of the scene manifest and SLAM configuration | SHA256 of `scenarios.yaml` and B's `slam.yaml` (S1) | Hashes recorded in `run_context.json` |
| SLAM values actually in effect | 5 loop-closure parameters and 2 minimum-movement thresholds | Read from `slam_actual_params.json` (requires `--record-slam-inputs`) |

**Source of the manifest:** the frozen values come from git commit `ab5b10d` itself and from two runs with the pinned versions: the 12-02 smoke test `bpin60116ee_branch_proposed_01` (Proposed) and the 12-02 fresh-clone trial `dryrun_branch_baseline_01` (Baseline). The 67 source hashes of both runs match `ab5b10d` exactly, and the shared parameters of both strategies are identical item by item.

## Files

- [c_freeze_manifest.json](c_freeze_manifest.json): the freeze manifest.
- [check_c_freeze.py](check_c_freeze.py): per-run check script, using only the Python standard library.
- [build_manifest.py](build_manifest.py): the script that generated the manifest, showing how it was produced. Do not regenerate it during the formal experiments.

## How to check each run

Run from the root of the C clone:

```bash
python3 05_validation/results/c_freeze_20261203/check_c_freeze.py \
  --log /path/to/d_runs/<run_id> --results results/<run_id>
```

- A last line of `RESULT PASS` with exit code 0 means the run used the frozen versions.
- `FAIL` lists exactly which file, parameter or option does not match. Do not merge such a run into the formal results; please send the output to C.
- `WARN` means the run did not use `--record-slam-inputs`, so the SLAM values actually in effect were not checked; all other items are checked as usual.

## Tests done

| Test | Result |
|---|---|
| 12-02 smoke test (Proposed, pinned versions) | PASS |
| 12-02 fresh-clone trial (Baseline, pinned versions) | PASS |
| 12-01 S1 regression `slams1_blocked_proposed_01` (old versions) | FAIL, 8 items in total: 3 test entry scripts differ, no teammate versions recorded, detector is `ea4a210`, SLAM parameters passed through a file |
| Changing two parameters of the smoke run (budget to 900 s, protection distance to 1 m) | FAIL, reporting exactly these two items |

## If something must change mid-way

If C's code or parameters must be changed during the formal experiments:

1. Generate a separate new freeze manifest for the modified commit and put it in a new dated directory.
2. Record runs before and after the change as two separate batches, and do not mix them in statistics.

The manifest in this directory stays unchanged.
