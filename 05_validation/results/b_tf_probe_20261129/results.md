# B's TF stall probe on C's original WSL host — 29 November 2026

Requested in B's `docs/TF_STALL_INVESTIGATION.md` (branch `feature/b-tf-stall-diagnostics`,
73403e6). One diagnostic run, not a formal strategy result and not a SLAM fix.

## Setup

- Host: C's original Windows 11 + WSL2 machine (kernel 6.6.87.2-microsoft-standard-WSL2).
- Packages: slam_toolbox 2.8.5, rclcpp 28.1.22, nav2_controller 1.3.13, rmw_fastrtps_cpp 8.4.4
  (`installed_versions.txt`).
- C: rebuilt from source equal to commit 9a4cea5; all 32 installed Python files match
  source by SHA256 (`install_check.json`).
- B: workspace copy used by C since 24 November (B f688e69 sources). B's probe, smoke test
  and analyzer copied unchanged from 73403e6 (`b_scripts/`, hashes in `SHA256SUMS.txt`).
- B's synthetic API smoke test passed first (`smoke_test.log`).
- Run `tf_default_bprobe_01`: branch map, exploration test, domain 207 (as C's earlier
  `tf_default_diag_01`), B's default SLAM file (`slam_b_default.yaml`, identical to the
  workspace `slam.yaml`). Actual parameters read back: `restamp_tf` false,
  `transform_timeout` 0.2. Wrapper: `tools/run_default_probe.py`.
- Probe started before the harness and stopped by SIGINT after mission cleanup.
  Harness, probe and analyzer all exited 0.

## Results

B's analyzer (`tf_analysis.json`) and C's alignment script (`correlation.json`) agree.

| System-clock step (heartbeat wall − monotonic) | map→odom receipt gap | Gap − step | Nav2 result in gap |
| --- | --- | --- | --- |
| −1.208 s at sim 15.03 | 1.228 s from sim 14.82 | 0.020 s | goal aborted, 102 (sim 15.0) |
| −1.542 s at sim 47.18 | 1.563 s from sim 47.01 | 0.021 s | goal aborted, 102 (sim 47.2) |
| −1.462 s at sim 79.33 | 1.482 s from sim 79.23 | 0.020 s | goal aborted, 102 (sim 79.6) |
| −1.399 s at sim 111.67 | 1.419 s from sim 111.50 | 0.020 s | no goal failed |

- Clock steps are 32.15, 32.15 and 32.34 s apart. Every step coincides with a map→odom
  gap and every gap over 0.2 s coincides with a step (4/4 both ways).
- Each gap equals the backward step plus one 0.02 s `transform_publish_period`.
- During the gaps: odom→base_footprint kept arriving (34–44 messages per gap), `/scan`
  kept arriving (6–7 per gap; whole-run max scan gap 0.203 s), `/clock` max gap 0.197 s.
- SLAM process CPU during the gaps was 2.8–6.5 % of one core; its threads were mostly in
  `futex_wait_queue` (waiting), not running.
- No map→odom stamp plateau over 0.5 s. odom→base_footprint max gap 0.039 s after
  sim 4.0 (0.361 s once during startup at sim 1.2).
- Image-time TF availability after sim 5 s: map 187/193, odom 193/193.
- Controller logged three future-extrapolation errors (requested 14.868 / 47.016 /
  79.452, short by 67 / 16 / 52 ms), matching the three 102 aborts. 8 navigation goals:
  5 succeeded, 3 aborted with 102.
- C mission: `exploration_exhausted_incomplete` (no detector running, as expected),
  0 recoveries, 0 failed sweeps, 14.85 m, sim 4.0–119.8 s. Gaps were under C's 2 s TF
  health limit, so no stale-TF halt occurred.

Separately, with no simulation running, a 150 s idle check on the same host recorded
backward system-clock steps of 1.7–2.2 s every ~32.2 s
(`../wsl_clock_check_20261129/clock_watch_idle_150s.txt`).

## Interpretation and limits

- In this run the map→odom pauses are explained by backward steps of the WSL system
  clock: the gaps start at the steps, last the step size plus one publish period, and SLAM
  is waiting, not busy. This matches B's source reading that slam_toolbox's TF loop
  sleeps with `rclcpp::Rate` on the SYSTEM clock.
- Not established: what steps the clock (Hyper-V time sync `hv_utils.timesync_implicit=1`
  and systemd-timesyncd are both active; neither is identified), why the earlier
  `tf_restamp_diag_01` run had no steps or gaps, and whether other teammates' WSL hosts
  behave the same way. No host time settings were changed.
- One run only; random seed not controlled.
