# Per-run results of the continuous-detection pilot

Within each scene the runs are listed in the order Baseline first, Proposed first, Baseline second, Proposed second. Each strategy is planned twice per scene, with seeds not controlled. Earlier runs used the old detector, so their data are measured differently.

In the tables, "—" means a missing record or not applicable. Distance and time distributions are listed as sample count, minimum, Q1, median, Q3, maximum. The V threshold is 0.25 m². Attempt entries are reconstructed by class and position; the time and position of each attempt are in the per-run metrics. The offline position error is the horizontal distance to the nearest ground-truth sign of the same class; the matched sign and error of each registration point, and the earliest time each ground-truth sign got a valid view, are in the offline ground-truth files.

## Experimental conditions and checks

W uses the worktree of the C branch `features/C_mission_planning` (HEAD `b66dd8a`), keeping the existing Proposed and distance-guard changes. This round only modified the launcher, adding launch parameters and an empty-ID link test. A's `ea4a210` was exported with a local git archive. B uses the existing local switch based on `f688e69`. Only one continuous detector is launched each time, and C associates by class_position. The old legacy branch keeps the original three per-class detectors. Ground-truth evaluation reads each run's world file and records after the run ends. [This round's source diff](pilot_source.diff) · [backup](before/) · [local exclude rule diff](local_exclude.diff) · [A file hashes](a_live_continuous_sha256.json) · [B and provenance record check](source_preflight.json)

The four unit test groups went from 267/270 to 271/274. In both cases only the 3 existing layout tests lacked the simulated maps outside W; all 4 new tests passed. The install audit before and after rebuilding g13_mission was 43/43 files matching both times. [Tests before](units_before.log) · [tests after](units_after.log) · [rebuild](rebuild.log) · [install before](install_before.json) · [install after](install_after.json)

Each run had its own ROS domain, and processes, the time sync service and disk were checked before running. step_watch samples in WSL about every 20 ms, recording a negative jump of the system clock relative to the monotonic clock of more than 50 ms as a jump-back. Each record includes the shutdown phase. The mission budget is 600 simulated seconds; the summarised time includes the final standstill and may therefore slightly exceed 600. The shared test fixture keeps the original launcher's Spin limit. [Historical domain check](domain_history.json) · [smoke gate](smoke_gate.json) · [per-run configuration and shutdown diagnostics](batch_audit.json)

## Preliminary smoke test

| Metric | branch · Baseline |
| --- | --- |
| Run status | Script passed |
| End reason | all_required_ids_registered |
| Completed / standstill verified | Yes / Yes |
| Simulated s / distance m | 121.2 / 9.074 |
| Registered / registered vs required per class | 3 / ELECTRIC 1/1, EXIT 1/1, VALVE 1/1 |
| Recoveries / sweep failures / navigation 102 | 0 / 0 / 0 |
| TF extrapolation log lines / clock jump-backs | 0 / 0 |
| Total detections published / by class | 84 / ELECTRIC 24, EXIT 25, VALVE 35 |
| Image frames with publications / multiple signs in one frame | 84 / 0 |
| B switch startup log / run context | Yes / Yes |
| Mapping valid / invalid / empty ID | 84 / 0 / 84 |
| Reasons for invalid mapping | 0 |
| C triggers / confirmations started / confirmations succeeded | 3 / 4 / 3 |
| Spatially matched attempt entries and counts | ELECTRIC#3 1, EXIT#1 2, VALVE#2 1 |
| Entries reaching the cap of 4 | 0 |
| images files / MiB | 84 / 0.241 |
| Ordinary frontier navigation legs | 3 |
| Distance to goal at low V, m, all TICKs | n=59 · 0.003 / 0.45 / 0.834 / 0.982 / 1.128 |
| Distance to goal at low V, m, after 5 s | n=42 · 0.003 / 0.339 / 0.624 / 0.864 / 0.965 |
| Low-V TICKs after 5 s, <2 m / ≥2 m from goal | 42 / 0 |
| First low V per leg after 5 s, distance to goal m | n=3 · 0.009 / 0.478 / 0.948 / 0.956 / 0.965 |
| Wall goals sent / arrived / rejected | 0 / 0 / 0 |
| Wall goal rejection reasons | 0 |
| Wall total / seen / abandoned / remaining m | 26.753 / 3.45 / 0 / 23.303 |
| Wall selection computation time, wall-clock s | No samples |
| Wall selection submit to return, wall-clock s | No samples |
| Registration horizontal error median / max m | 0.02 / 0.047 |
| Several registrations nearest to the same ground-truth sign | None |
| Signs with a valid view / signs in scene | 2 / 3 |
| Evidence | [Per-run metrics](metrics/pilot_smoke_branch_baseline_01.json) · [Offline ground truth](truth/pilot_smoke_branch_baseline_01.json) · [Clock and disk](runs/pilot_smoke_branch_baseline_01_monitor.json) · [Run result](runs/pilot_smoke_branch_baseline_01/test_result.json) |

## branch

| Batch | Run ID | Run status |
| --- | --- | --- |
| Baseline 1 | pilot_branch_baseline_01 | Script passed |
| Proposed 1 | pilot_branch_proposed_01 | Script passed |
| Baseline 2 | pilot_branch_baseline_02 | Script passed |
| Proposed 2 | pilot_branch_proposed_02 | Script passed |

| Metric | Baseline 1 | Proposed 1 | Baseline 2 | Proposed 2 |
| --- | --- | --- | --- | --- |
| Run status | Script passed | Script passed | Script passed | Script passed |
| End reason | time_budget | all_required_ids_registered | time_budget | all_required_ids_registered |
| Completed / standstill verified | No / Yes | Yes / Yes | No / Yes | Yes / Yes |
| Simulated s / distance m | 601.8 / 59.282 | 197.799 / 17.722 | 601.8 / 52.239 | 108.798 / 9.732 |
| Registered / registered vs required per class | 2 / ELECTRIC 1/1, EXIT 0/1, VALVE 1/1 | 3 / ELECTRIC 1/1, EXIT 1/1, VALVE 1/1 | 2 / ELECTRIC 1/1, EXIT 0/1, VALVE 1/1 | 3 / ELECTRIC 1/1, EXIT 1/1, VALVE 1/1 |
| Recoveries / sweep failures / navigation 102 | 0 / 1 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| TF extrapolation log lines / clock jump-backs | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Total detections published / by class | 118 / ELECTRIC 61, EXIT 13, VALVE 44 | 110 / ELECTRIC 65, EXIT 23, VALVE 22 | 131 / ELECTRIC 69, EXIT 13, VALVE 49 | 70 / ELECTRIC 24, EXIT 20, VALVE 26 |
| Image frames with publications / multiple signs in one frame | 118 / 0 | 110 / 0 | 131 / 0 | 70 / 0 |
| B switch startup log / run context | Yes / Yes | Yes / Yes | Yes / Yes | Yes / Yes |
| Mapping valid / invalid / empty ID | 118 / 0 / 118 | 110 / 0 / 110 | 131 / 0 / 131 | 70 / 0 / 70 |
| Reasons for invalid mapping | 0 | 0 | 0 | 0 |
| C triggers / confirmations started / confirmations succeeded | 4 / 6 / 2 | 3 / 4 / 3 | 4 / 6 / 2 | 3 / 4 / 3 |
| Spatially matched attempt entries and counts | ELECTRIC#3 1, EXIT#1 4, VALVE#2 1 | ELECTRIC#2 1, EXIT#1 2, VALVE#3 1 | ELECTRIC#3 1, EXIT#1 4, VALVE#2 1 | ELECTRIC#3 1, EXIT#1 2, VALVE#2 1 |
| Entries reaching the cap of 4 | 1 | 0 | 1 | 0 |
| images files / MiB | 118 / 0.342 | 110 / 0.331 | 131 / 0.378 | 70 / 0.211 |
| Ordinary frontier navigation legs | 5 | 5 | 5 | 3 |
| Distance to goal at low V, m, all TICKs | n=120 · 0.005 / 0.314 / 0.779 / 1.048 / 1.29 | n=107 · 0.005 / 0.273 / 0.768 / 1.003 / 1.309 | n=137 · 0.005 / 0.371 / 0.692 / 1.22 / 1.25 | n=30 · 0.236 / 0.76 / 1.011 / 1.022 / 1.134 |
| Distance to goal at low V, m, after 5 s | n=107 · 0.005 / 0.27 / 0.682 / 1.177 / 1.29 | n=93 · 0.005 / 0.258 / 0.662 / 0.989 / 1.309 | n=120 · 0.005 / 0.294 / 0.779 / 1.221 / 1.25 | n=14 · 0.236 / 0.45 / 0.708 / 0.904 / 0.999 |
| Low-V TICKs after 5 s, <2 m / ≥2 m from goal | 107 / 0 | 93 / 0 | 120 / 0 | 14 / 0 |
| First low V per leg after 5 s, distance to goal m | n=5 · 0.041 / 0.538 / 0.884 / 0.972 / 1.29 | n=5 · 0.028 / 0.124 / 0.928 / 0.977 / 1.309 | n=5 · 0.005 / 0.1 / 0.571 / 0.927 / 1.25 | n=1 · 0.999 / 0.999 / 0.999 / 0.999 / 0.999 |
| Wall goals sent / arrived / rejected | 20 / 19 / 1 | 0 / 0 / 0 | 16 / 15 / 0 | 0 / 0 / 0 |
| Wall goal rejection reasons | sweep_failed 1 | 0 | 0 | 0 |
| Wall total / seen / abandoned / remaining m | 32.089 / 26.126 / 2.345 / 3.618 | 32.494 / 8.207 / 0 / 24.286 | 33.475 / 25.145 / 2.402 / 5.927 | 24.886 / 5.083 / 0 / 19.804 |
| Wall selection computation time, wall-clock s | n=20 · 0.087 / 0.117 / 0.168 / 0.245 / 0.357 | No samples | n=16 · 0.095 / 0.126 / 0.164 / 0.259 / 0.35 | No samples |
| Wall selection submit to return, wall-clock s | n=20 · 0.198 / 0.198 / 0.201 / 0.399 / 0.402 | No samples | n=16 · 0.199 / 0.201 / 0.201 / 0.4 / 0.402 | No samples |
| Registration horizontal error median / max m | 0.034 / 0.05 | 0.024 / 0.064 | 0.033 / 0.039 | 0.023 / 0.031 |
| Several registrations nearest to the same ground-truth sign | None | None | None | None |
| Signs with a valid view / signs in scene | 3 / 3 | 1 / 3 | 3 / 3 | 3 / 3 |
| Evidence | [Per-run metrics](metrics/pilot_branch_baseline_01.json) · [Offline ground truth](truth/pilot_branch_baseline_01.json) · [Clock and disk](runs/pilot_branch_baseline_01_monitor.json) · [Run result](runs/pilot_branch_baseline_01/test_result.json) | [Per-run metrics](metrics/pilot_branch_proposed_01.json) · [Offline ground truth](truth/pilot_branch_proposed_01.json) · [Clock and disk](runs/pilot_branch_proposed_01_monitor.json) · [Run result](runs/pilot_branch_proposed_01/test_result.json) | [Per-run metrics](metrics/pilot_branch_baseline_02.json) · [Offline ground truth](truth/pilot_branch_baseline_02.json) · [Clock and disk](runs/pilot_branch_baseline_02_monitor.json) · [Run result](runs/pilot_branch_baseline_02/test_result.json) | [Per-run metrics](metrics/pilot_branch_proposed_02.json) · [Offline ground truth](truth/pilot_branch_proposed_02.json) · [Clock and disk](runs/pilot_branch_proposed_02_monitor.json) · [Run result](runs/pilot_branch_proposed_02/test_result.json) |

| Proposed metric | Proposed 1 | Proposed 2 |
| --- | --- | --- |
| Alternative computation results | 0 | 0 |
| Alternative computation reasons | 0 | 0 |
| Total throttles | 0 | 0 |
| Throttle reasons | 0 | 0 |
| Switch requests | 0 | 0 |
| Effective switches | 0 | 0 |
| Results discarded as near_goal | 0 | 0 |
| Strategy calls held because <2 m from goal (reconstructed) | 32 | 6 |
| Of which the current gain was also below the threshold | 16 | 3 |
| Old goal selected again by normal point selection | 0 | 0 |

## loop

| Batch | Run ID | Run status |
| --- | --- | --- |
| Baseline 1 | pilot_loop_baseline_01 | Script passed |
| Proposed 1 | pilot_loop_proposed_01 | Script passed |
| Baseline 2 | pilot_loop_baseline_02 | Script passed |
| Proposed 2 | pilot_loop_proposed_02 | Script passed |

| Metric | Baseline 1 | Proposed 1 | Baseline 2 | Proposed 2 |
| --- | --- | --- | --- | --- |
| Run status | Script passed | Script passed | Script passed | Script passed |
| End reason | all_required_ids_registered | all_required_ids_registered | time_budget | time_budget |
| Completed / standstill verified | Yes / Yes | Yes / Yes | No / Yes | No / Yes |
| Simulated s / distance m | 563.799 / 64.313 | 529.2 / 52.998 | 601.8 / 61.903 | 601.8 / 60.898 |
| Registered / registered vs required per class | 6 / ELECTRIC 2/2, EXIT 2/2, VALVE 2/2 | 6 / ELECTRIC 2/2, EXIT 2/2, VALVE 2/2 | 5 / ELECTRIC 1/2, EXIT 2/2, VALVE 2/2 | 5 / ELECTRIC 1/2, EXIT 2/2, VALVE 2/2 |
| Recoveries / sweep failures / navigation 102 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| TF extrapolation log lines / clock jump-backs | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Total detections published / by class | 242 / ELECTRIC 101, EXIT 57, VALVE 84 | 249 / ELECTRIC 93, EXIT 94, VALVE 62 | 266 / ELECTRIC 28, EXIT 98, VALVE 140 | 246 / ELECTRIC 38, EXIT 106, VALVE 102 |
| Image frames with publications / multiple signs in one frame | 242 / 0 | 249 / 0 | 266 / 0 | 246 / 0 |
| B switch startup log / run context | Yes / Yes | Yes / Yes | Yes / Yes | Yes / Yes |
| Mapping valid / invalid / empty ID | 242 / 0 / 242 | 249 / 0 / 249 | 266 / 0 / 266 | 246 / 0 / 246 |
| Reasons for invalid mapping | 0 | 0 | 0 | 0 |
| C triggers / confirmations started / confirmations succeeded | 7 / 9 / 6 | 6 / 7 / 6 | 7 / 10 / 5 | 6 / 7 / 5 |
| Spatially matched attempt entries and counts | ELECTRIC#3 1, ELECTRIC#4 3, EXIT#1 2, EXIT#6 1, VALVE#2 1, VALVE#5 1 | ELECTRIC#3 1, ELECTRIC#5 1, EXIT#1 2, EXIT#4 1, VALVE#2 1, VALVE#6 1 | ELECTRIC#5 1, EXIT#1 2, EXIT#3 3, VALVE#2 3, VALVE#4 1 | ELECTRIC#5 1, EXIT#1 3, EXIT#4 1, VALVE#2 1, VALVE#3 1 |
| Entries reaching the cap of 4 | 0 | 0 | 0 | 0 |
| images files / MiB | 242 / 0.653 | 249 / 0.637 | 266 / 0.769 | 246 / 0.708 |
| Ordinary frontier navigation legs | 5 | 7 | 7 | 8 |
| Distance to goal at low V, m, all TICKs | n=84 · 0.006 / 0.113 / 0.478 / 1.203 / 3.056 | n=381 · 0.057 / 0.307 / 0.307 / 0.595 / 6.535 | n=348 · 0.034 / 0.552 / 2.542 / 5.35 / 10.846 | n=101 · 0.008 / 0.164 / 0.356 / 0.737 / 3.342 |
| Distance to goal at low V, m, after 5 s | n=84 · 0.006 / 0.113 / 0.478 / 1.203 / 3.056 | n=377 · 0.057 / 0.307 / 0.307 / 0.564 / 6.165 | n=299 · 0.034 / 0.457 / 1.538 / 4.545 / 10.319 | n=99 · 0.008 / 0.163 / 0.34 / 0.68 / 3.161 |
| Low-V TICKs after 5 s, <2 m / ≥2 m from goal | 71 / 13 | 328 / 49 | 162 / 137 | 92 / 7 |
| First low V per leg after 5 s, distance to goal m | n=5 · 0.61 / 0.612 / 0.707 / 1.152 / 3.056 | n=6 · 0.819 / 0.888 / 1.111 / 2.209 / 6.165 | n=7 · 0.619 / 0.687 / 0.735 / 3.089 / 10.319 | n=6 · 0.356 / 0.75 / 0.873 / 1.299 / 3.161 |
| Wall goals sent / arrived / rejected | 9 / 8 / 1 | 16 / 15 / 0 | 13 / 12 / 0 | 9 / 8 / 0 |
| Wall goal rejection reasons | navigation_timeout 1 | 0 | 0 | 0 |
| Wall total / seen / abandoned / remaining m | 62.421 / 25.439 / 1.698 / 35.284 | 64.012 / 23.041 / 0.924 / 40.046 | 70.401 / 28.282 / 1.988 / 40.131 | 73.325 / 19.542 / 1.696 / 52.087 |
| Wall selection computation time, wall-clock s | n=9 · 2.099 / 2.115 / 2.153 / 2.234 / 2.275 | n=16 · 0.909 / 1.017 / 1.142 / 1.266 / 1.611 | n=13 · 0.046 / 1.729 / 1.945 / 2.001 / 2.43 | n=9 · 1.268 / 1.291 / 1.799 / 1.849 / 1.89 |
| Wall selection submit to return, wall-clock s | n=9 · 2.199 / 2.199 / 2.202 / 2.4 / 2.4 | n=16 · 0.999 / 1.199 / 1.2 / 1.399 / 1.8 | n=13 · 0.201 / 1.8 / 1.999 / 2.005 / 2.441 | n=9 · 1.398 / 1.401 / 1.804 / 2 / 2.001 |
| Registration horizontal error median / max m | 0.037 / 0.076 | 0.296 / 2.099 | 0.027 / 0.213 | 0.065 / 0.475 |
| Several registrations nearest to the same ground-truth sign | None | loop_sign_exit_00, loop_sign_valve_03 | None | None |
| Signs with a valid view / signs in scene | 4 / 6 | 0 / 6 | 2 / 6 | 2 / 6 |
| Evidence | [Per-run metrics](metrics/pilot_loop_baseline_01.json) · [Offline ground truth](truth/pilot_loop_baseline_01.json) · [Clock and disk](runs/pilot_loop_baseline_01_monitor.json) · [Run result](runs/pilot_loop_baseline_01/test_result.json) | [Per-run metrics](metrics/pilot_loop_proposed_01.json) · [Offline ground truth](truth/pilot_loop_proposed_01.json) · [Clock and disk](runs/pilot_loop_proposed_01_monitor.json) · [Run result](runs/pilot_loop_proposed_01/test_result.json) | [Per-run metrics](metrics/pilot_loop_baseline_02.json) · [Offline ground truth](truth/pilot_loop_baseline_02.json) · [Clock and disk](runs/pilot_loop_baseline_02_monitor.json) · [Run result](runs/pilot_loop_baseline_02/test_result.json) | [Per-run metrics](metrics/pilot_loop_proposed_02.json) · [Offline ground truth](truth/pilot_loop_proposed_02.json) · [Clock and disk](runs/pilot_loop_proposed_02_monitor.json) · [Run result](runs/pilot_loop_proposed_02/test_result.json) |

| Proposed metric | Proposed 1 | Proposed 2 |
| --- | --- | --- |
| Alternative computation results | switched 1 | switched 1 |
| Alternative computation reasons | switch_applied 1 | switch_applied 1 |
| Total throttles | 0 | 0 |
| Throttle reasons | 0 | 0 |
| Switch requests | 1 | 1 |
| Effective switches | 1 | 1 |
| Results discarded as near_goal | 0 | 0 |
| Strategy calls held because <2 m from goal (reconstructed) | 57 | 19 |
| Of which the current gain was also below the threshold | 51 | 10 |
| Old goal selected again by normal point selection | 0 | 0 |

### Details of effective switches

| Run | Effective time s | Old / new goal | V / alternative expected m² | Robot distance to old goal at request / effect m | Distance between old and new goals m | Old goal reselected later | New goal reached later |
| --- | --- | --- | --- | --- | --- | --- | --- |
| pilot_loop_proposed_01 | 246 | frontier_40_1 / proposed_41_243 | 0.23 / 0.375 | 2.429 / 2.289 | 5.902 | No | No |
| pilot_loop_proposed_02 | 228 | frontier_38_1 / proposed_39_224 | 0.208 / 0.525 | 2.617 / 2.445 | 7.267 | No | Yes |
