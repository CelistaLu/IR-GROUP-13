# Pilot results review (2026-11-30)

Read-only offline analysis: no simulation was rerun, and no source code or run data was modified. Ground truth is used only for evaluation.

## 1. loop Proposed run 1: the 2.1 m error and 0/6 qualified views both come from a SLAM jump, not oblique false detections

- map→odom jumped by 2.54 m (−3.1°) at mission time 261.2 s and peaked at 2.72 m at 279 s. At the same moment, the navigation after the switch aborted with Nav2 103.
- The 3 accurate registrations were all before the jump (errors 0.015 / 0.045 / 0.069 m), and the 3 registrations with large errors were all after it. After transforming each observation back to the original frame using the pre-jump map→odom (`split_registrations_output.txt`):
  - C_EXIT_2: from 2.35 m away from exit_01 to 0.23 m. It is the second EXIT (exit_01), not a duplicate registration of exit_00; the ground-truth file matched it to exit_00 because the position had been shifted as a whole by about 2.6 m.
  - C_ELECTRIC_2: from 1.61 m to 0.13 m (electric_04).
  - C_VALVE_2: from 0.53 m to 0.34 m (valve_03); this is the only true duplicate registration. The remaining offset is estimated to come from about 260 s of subsequent odometry drift.
  - The observations used by these three registrations were taken at 1.0–1.3 m with incidence angles of 1–32°, which are normal viewing angles.
- This run actually found 5 different signs and missed valve_02; one sign was registered twice, so the online verdict of 6/6 complete is wrong.
- 0/6 qualified views (`goodview_breakdown_output.txt`): compared with Baseline run 1, only 28% of obstacle cells in this run's final map match within 0.10 m (88% between the two Baseline runs), and the number of obstacle cells is nearly twice that of a normal map, indicating ghosting in the map. The evaluation uses this map to check line-of-sight occlusion, so even taking only pre-jump frames gives 0/6; without the occlusion check, geometry alone gives 2/6. 0/6 reflects the evaluation being dragged down by the distorted map, not the camera actually failing to see the signs.
- Proposed run 2 also had a 1.03 m jump at 486 s, and its final map is also distorted (39%). But that switch happened at 222–224 s and is unrelated to the jump. Neither Baseline run had a significant jump (maximum 0.18 m). The sample is currently too small to attribute the jumps to the strategy.

## 2. No detection when facing a sign square-on: A's unique_pose rejects two solutions; incidence angle and distance are the key

- A's `unique_pose` solves with `solvePnPGeneric(SOLVEPNP_IPPE)` and requires exactly 1 solution with reprojection error ≤ 2.0 px and positive depth. The corners come from `approxPolyDP` and are whole pixels.
- Calling A's original function offline (`ippe_frontal_probe_output.txt`):
  - With the sign facing the robot square-on, only 2% are accepted at 1.4 m and 0% at 2.0 m;
  - With the sign tilted 10° relative to the line of sight, 100% are accepted at 1.4 m; full acceptance needs 20° at 1.8 m, 30° at 2.0 m and 40° at 2.5 m;
  - Turning only the camera (yaw-offset retry) still leaves the sign square-on to the line of sight, and only 7–14% are accepted at 1.4 m.
- Using the 7 runs without a SLAM jump, counting the ground-truth signs that should be visible in each frame (`detection_rate_by_view_output.txt`; occlusion not considered, so this is a lower bound):
  - 1.6–3.0 m with incidence angle < 10°: 683 frames, 0 detected;
  - 1.2–1.6 m: 24% detected at incidence 0–10°, 90% at 10–20°;
  - 1.6–2.0 m with incidence 20–30°: 95%; 2.0–2.5 m with incidence 30–60°: 85%.
- So the difference in results on branch comes from the stopping position facing EXIT square-on. Whether a yaw-offset retry succeeds depends on the chance outcome of corner rounding while stationary and is unrelated to the strategy.

## 3. What triggered the SLAM jumps (supplementary check)

- Loop-closure evidence: slam_toolbox does not print loop closures at INFO level by default, but after every loop closure it calls Ceres for pose-graph optimisation, and every Ceres solve prints a `preprocessor.cc:67 ... num_threads` warning. Converting the times of these lines in launch.log to mission time (the wall-clock to simulation-time mapping is taken from mission.log):
  - loop_proposed_01: 21 consecutive solves at 255.6–261.0 s, followed by a 2.54 m jump detected at 261.4 s; there were no solves around the 1.25 m jump-back at 465.8 s, which should be a correction made by scan matching on the already distorted map.
  - loop_proposed_02: two solves at 485.6 and 486.2 s, followed by a jump detected at 486.6 s.
  - loop_baseline_02: 48 solves in total (309–337 s, 486 s, 500–504 s, 534 s); the maximum change of map→odom within 2 s was only 0.29 m, and the final map matches baseline_01 at 88%, so these were correct loop closures.
  - The other 6 runs have no solve records.
- What the robot was doing at the jumps (C's action records, cmd_vel, odometry velocity recorded by B): all three times it was navigating forward normally, with linear velocity 0.18–0.46 m/s and angular velocity no more than 0.47–0.71 rad/s; it was not sweeping in place, turning sharply or braking hard. baseline_02 had higher angular velocity (0.68–0.79 rad/s) during its correct loop closures without problems. The hypothesis "turning too fast, scan matching lost lock" does not hold.
- Perceptual similarity (`slam_aliasing_check.py`, output in `slam_aliasing_check_output.txt`): on baseline_01's map, a 360-beam laser scan was simulated from both the true pose and the pose SLAM jumped to:
  - 261 s: the two places are 2.52 m apart, and 49% of rays differ in range by less than 0.2 m; for offsets of the same distance in other directions, the median is 12% and the maximum 18%. This shows that the two parallel corridors are hard to tell apart in the laser, consistent with a false loop-closure match.
  - 486 s: 44%, with a control median of 4%, but one direction reached 43%, so the evidence is weaker.
- Parameters: B's SLAM configuration does not set loop-closure parameters, so the slam_toolbox 2.8.5 defaults are used (loop_search_maximum_distance 3.0, loop_match_minimum_response_coarse 0.35 / fine 0.45, loop_match_minimum_chain_size 10). But it sets minimum_travel_distance / heading to 0.05 m / 0.05 rad (default 0.5 / 0.5), making pose-graph nodes about 10 times denser and increasing the number of loop-closure attempts accordingly (this is an inference). The runtime slam_actual_params.log is empty because the parameter query failed, so the values above are taken from the configuration file.
- Conclusion: both large jumps were directly triggered by loop-closure optimisation, and the one at 261 s has strong evidence of perceptual aliasing. The jumps are unrelated to in-place rotation. There are only 4 loop runs so far, and jumps appeared only in the 2 Proposed runs, but baseline_02 also performed loop closures (correct ones), so the jumps cannot yet be attributed to the strategy.
