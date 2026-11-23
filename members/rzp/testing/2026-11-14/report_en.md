# Localization integration validation report

Date: 14 November 2026 · Group 13 · Run nav_01

## 1. Assignment and scope

The assigned work was to run the localization branch README in the available environment, verify startup, mapping, navigation and display, record problems, and prepare follow-up tests for repeated observations of one sign, unreachable targets and mission timeout. This report documents one A/B integration session on 14 November 2026. It is not a completed autonomous inspection mission or a strategy-comparison experiment.

## 2. Environment and source

Ubuntu 24.04.5 LTS in VMware; ROS 2 Jazzy. B: feature/b-localization, observed branch commit 92d9b05acce593fdc15b9d9184505b5247b2b4a4. A: downloaded features/A_simulation archive; exact A commit not captured. The working tree combined the two members directories. A’s utm_nav.rviz differed from B’s reference hash inventory; this limits exact reproduction. colcon built g13_interfaces and g13_localization. rosdep installation was confirmed on screen. Source archives were downloaded manually at test time. Update (15 November 2026): this validation package (32 files) has since been committed to the group GitHub repository on branch feature/rzp-validation under members/rzp/testing/2026-11-14/ and is open for review as draft PR #2 (not yet merged).

## 3. Verified results

39 offline tests passed; two packages built. The isolated ROS smoke suite passed both tests (2.282 s), using synthetic wheel states/detections. After a diagnostic-script fix and CLI discovery refresh, /odom had one wheel_odometry publisher; joint states, 320 × 240 camera parameters, image headers and map-to-camera TF were received. SLAM was active. Navigation activated and all four action-level expectations were met: reachable goal succeeded, repeat succeeded, outside-map goal aborted with code 204, and a subsequent reachable request succeeded. See test_matrix.csv for the exact boundary of each result.

## 4. Navigation interpretation

The first request targeted map (0.5, 0). Navigation logs subsequently show the robot at approximately (0.31, 0), consistent with tolerance-based arrival; no independent ground-truth localization error was measured. The repeated request and post-failure request started within the same goal neighbourhood, so their rapid success demonstrates request handling, not two further substantial traversals. The (100,100) test establishes rejection of a goal outside the current map, not all obstacle-blocked or unreachable in-map cases. These four deliberately selected cases must not be reported as an unbiased navigation success rate.

## 5. Recorded telemetry

Run nav_01 contains 22,202 pose rows and 800 map-area rows. Simulation timestamps span 2.232–801.468 s (799.236 s recorded); this includes idle time and is not mission completion time. Sum of odometry increments is 0.3201 m, without noise filtering. 9,308 pose rows (41.92%) have image-time-independent, same-odometry-stamp map TF available to the recorder. Missing map fields are kept missing. Known grid area changed from 2.9575 to 10.7350 m²; final known free area is 9.8275 m². These are observed occupancy-grid areas, not ground-truth coverage. No backward odometry timestamps were found (0 reversals).

## 6. Saved map and figures

Saved map: 139 × 88 cells, 0.05 m/cell; YAML origin (-1.45, -0.95, 0). Extent is 6.95 × 4.40 m, not a measure of fully explored free space. Figures show odometry x/y, known-grid area, measured linear velocity, and the saved occupancy image. The image is a partial local map from a short navigation test, not the complete underground layout. Raw CSVs and PGM/YAML are included for independent reproduction.

## 7. Issues and changes

Seven findings are recorded in issue_register.csv. The immediate runtime_check failure came from nounset before ROS setup; the tested workaround was an in-place edit of scripts/runtime_check.sh (sed -i 's/^set -u$/set +u/', documented in reproduction_notes.md); no separate patch file is distributed with this package. A maintained fix should scope nounset suppression to environment setup only. Initial topic absence recovered after restarting ROS CLI discovery, but the root cause is not proven. TF stream timeouts are misleadingly labelled failures. RViz emitted a shader error despite visible map display. Recorder metadata remains recording after shutdown because the source does not finalize it. The original metadata and all failed checks are retained, not rewritten as success.

## 8. Follow-up tests and dependencies

Priority 1: integrate real detector output with the B mapper and C confirmation/association; test one sign across frames and a leave/revisit sequence, checking final unique count remains one. Priority 2 (demonstrated in the 2026-11-15 follow-up run, see 03_FOLLOWUP_RUN_20261115.md): an in-map walled-off target was issued; the planner found no path, attempted 16 recoveries over ~29 s, terminated ABORTED with no false success, and the robot stopped. A predeclared retry/deadline rule and a logged measured-velocity dwell are still to be added for a fully numeric record. Priority 3: trigger C mission timeout using a short predeclared simulation-time budget, cancel the active goal, verify velocity thresholds and dwell, and retain missing targets. Also test pause/unpause, missing/stale image TF, no-frontier with missing sign, stale wheel feedback and confirmed-marker display. Numeric tolerances, time budgets, association rules and stop thresholds must be agreed before experiments. Detailed procedures are in followup_test_plan.md.

## 9. Evidence limits and handover

As of this nav_01 session, no real sign detection, unique-sign confirmation, full autonomous mission, mission-timeout validation, independent truth alignment, multi-map comparison or two-strategy experiment was completed. (Update 2026-11-15: an in-map unreachable goal and a post-failure recovery goal were subsequently demonstrated at action level in run rzp_followup_20261115_01; the remaining items stay open.) The synthetic mapper test is interface evidence only. No full RViz screenshot sequence was retained in the exported evidence; the saved map and logs are supplied instead. Raw metadata is not a mission certificate. Use this package as a preliminary environment/integration validation deliverable and a concrete plan for the next group integration session.