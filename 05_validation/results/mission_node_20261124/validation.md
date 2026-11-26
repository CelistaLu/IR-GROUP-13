# ROS mission integration — 24 November 2026

Local ROS 2 Jazzy / Gazebo Harmonic simulation in WSL Ubuntu. No physical robot
test, commit, push, teammate-source edit or work-progress update was performed.
The requested final sequence passed: exploration, single-EXIT MVP, camera dropout.
This does not establish general sign identity, perception accuracy or robust
navigation across scenes. `class_position` has synthetic workflow coverage only.

## Implementation and identity contract

The package is `03_src/ros/g13_mission`. Its README describes build, launch,
parameters, outputs and the asynchronous execution model. The unchanged
MissionMachine and BaselineStrategy are installed from their original source
directories, together with the shared FrontierSelector and updated TargetRegister.
There is one dispatch site, in a simulation-time timer. ROS futures never call
the mission core themselves. No runtime truth subscription or cmd_vel publisher
was introduced.

| Mode | Completion | CSV identity | B evaluator |
|---|---|---|---|
| `trust_id` | Required inventory IDs from B's scenarios.yaml | Original inventory IDs, unchanged | Compatible schema/IDs; this does not itself certify evaluation accuracy |
| `class_position` | Required count for each class from scenarios.yaml, represented by generated instance slots | C IDs such as `VALVE_1` | **Do not submit**; summary records `association_mode=class_position` and `b_evaluator_compatible=false` |

No runtime instance-to-inventory mapping exists. No sign truth position enters
association, confirmation or completion. Final identity policy remains a group
decision: one sign per class, visual IDs, or offline nearest-position matching in
B's evaluator. None of these new policies has been implemented.

B's interface contract requires inventory IDs for its evaluator. The user's
clarification resolves the class-position conflict by keeping its generated IDs
and explicitly excluding those exports from that evaluator. The actual packaged
inventory path is `src/g13_localization/config/scenarios.yaml`.

## Tests and retained failures

| Final suite | Passed | Failed | Skipped |
|---|---:|---:|---:|
| Existing mission core | 60 | 0 | 0 |
| Existing frontier suite | 41 | 0 | 0 |
| Target register, including original 9 | 16 | 0 | 0 |
| ROS-free association/evidence/health/stop and class-count workflow | 26 | 0 | 0 |
| Action-adapter mocks using installed ROS message types, no graph | 9 | 0 | 0 |
| **Total in WSL** | **152** | **0** | **0** |

Logs: `unit_*.txt` and `unit_suites.json`. A separate Windows run without ROS
passed all 26 adapter pure-Python tests and skipped the 9 ROS-type mock tests;
see `unit_windows_no_ros.txt`. These are not live integration results.

The initial Windows frontier check had seven import errors because NumPy was
unavailable there; `before_frontiers.txt` is retained, and all 41 subsequently
passed in WSL. A newly added synthetic workflow test initially omitted the
register's required `min_valid_detections` argument: that single setup error is
retained in `unit_identity_initial_failure.txt`; the corrected test passes.

## Final live sequence

All three runs used identical runtime C source hashes, B's default SLAM file,
BaselineStrategy, `trust_id`, a fresh ROS domain and Gazebo partition, and B's
`start_with_a.sh` with navigation and recording enabled. A's all-in-one launcher
was never started. Their C results are under `C_Exploration_Mission/results/`;
full launch/detector/parameter/recorder logs are in the matching directories here.

| Test / run ID | Observed result | Time and distance | Motion outcomes |
|---|---|---|---|
| Exploration — `c_branch_b_default_06` | `exploration_exhausted_incomplete`, zero targets, verified final stop | 121.200 simulation s; 16.652 m; 6 navigation goals | 3 succeeded, 3 aborted with TF error 102; 3/3 sweeps succeeded |
| Single EXIT — `c_single_exit_mvp_01` | `COMPLETED`, one `sign_exit` CSV row, verified final stop | 7.200 simulation s; 0.068 m; 1 navigation goal | Goal cancelled for confirmation; one successful confirmation attempt |
| Camera dropout — `c_camera_dropout_01` | `HALT_RECOVER`, verified stop, then resumed exploration | 19.398 simulation s until deliberate test shutdown; 1.350 m | 3 navigation goals: 2 deliberately cancelled, 1 TF-error abort; one recovery |

The fault test ends through SIGINT after observing resumed navigation. Its
`completed=false` / `unrecoverable_fault` summary reflects the unchanged core's
handling of `FATAL(error=operator_shutdown)`, not a failure to recover from the
camera outage. The fault protocol passed; this short run did not complete a mission.

### Exploration and historical comparison

Coverage was evaluated **offline after shutdown**, using the existing wall-geometry
rasterizer, fixed spawn alignment and 0.23 m reachable-centre clearance. Truth
geometry was never fed back into the runtime node. Known map area alone is not
coverage, and the table is not a controlled strategy comparison.

| Branch run | Interior known cells | Reachable centres known | Distance | Goals | Time |
|---|---:|---:|---:|---:|---|
| Historical `05_validation/results/cleanup_full1` | 98.613% | 100% | 20.685 m | 9/9 succeeded | 147.12 wall s, from historical report |
| Integration `c_branch_b_default_05` | 99.732% | 100% | 13.674 m | 5/6 succeeded | 107.400 simulation s; 118.59 harness wall s |
| Final `c_branch_b_default_06` | 99.781% | 100% | 16.652 m | 3/6 succeeded | 121.200 simulation s; 131.56 harness wall s |

Harness wall time includes startup and is not the same timing boundary as the
historical run. The older explorer, SLAM settings, cleanup settings and sweep
behavior differ; random seeds were not controlled. These numbers are descriptive,
not evidence of a repeatable speedup. The final run left 0.045 m² of unknown
interior cells, all within 0.10 m of reference walls. Its TF extrapolation errors
remain in `launch.log`; they were not removed or attributed to C without evidence.

### Single-EXIT evidence

The harness recreated B's documented single-board fixture before starting Gazebo:
remove the other two signs and place EXIT at `[-0.8, 0.12, 0.34, 0, 0, pi+0.45]`.
This matches B's `run_live_handoff.py` fixture (handoff revision `918379e`). Only
the copied fixture is modified. A uses real camera images/PnP and the manually
configured inventory ID; the fixture pose is never supplied to A/B/C perception.
C uses the explicit inventory subset `required_target_ids=[sign_exit]`.

- Navigation cancellation reached terminal state before confirmation.
- Measured stop acknowledgement: 6.600 s, with 1.008 s of B odometry below thresholds.
- Evidence acquisition stamps: 7.200, 8.601 and 9.801 simulation seconds.
- Three distinct saved PNGs exist; accepted positional spread is 0 m in this
  stopped-camera fixture. This is not an independent localization accuracy result.
- CSV confirmation stamp: 9.861 s. Exported position is approximately
  `(1.198364, 0.119151, 0.326030)` in `map`.
- Core reached COMPLETED at 10.200 s; final stop/save at 11.202 s.
- B's recorder closed cleanly. Its 2 startup-invalid observations remain in the
  recorder log and did not enter C confirmation.

The output columns are exactly
`target_id,class_label,stamp,x,y,z,frame_id,image_ref`. `image_ref` is A's basename;
retain `c_single_exit_mvp_01/images/` with the CSV. The last evidence image was
also visually inspected and contains the EXIT board.

### Fault and stopping evidence

The camera gate forwards real messages, then withholds delivery **to C only**
from 6.201 to 12.201 simulation seconds. It does not manufacture images, velocities,
odometry or detector output. The physical simulated camera continues operating.

| Milestone | Simulation time |
|---|---:|
| Camera delivery withheld | 6.201 s |
| SENSOR_STALE / HALT_RECOVER / cancel requested | 8.202 s |
| Navigation terminal result | 8.223 s |
| Verified stop acknowledgement | 9.600 s |
| Delivery restored | 12.201 s |
| Recovery to EXPLORE | 12.600 s |
| Next navigation goal sent | 13.200 s |

B's independent recorder contains 33 odometry samples across the stop dwell
(8.424–9.576 s, 1.152 s). Maximum recorded speed was 0.016804 m/s and angular
speed approximately zero; maximum sample gap was 0.036 s. Final stopping was
also verified. Every sent motion action in the final three tests has a terminal
result, and their logs show zero overlapping motion goals. Detailed checks are
in `audit_results.json`; this uses measured wheel odometry, not ground truth.

## Earlier live attempts retained

| Run | Outcome and correction |
|---|---|
| `c_branch_b_default_01` | Startup failed: B's committed shell script has CRLF. Execute an LF-normalized in-memory copy with original `$0`; do not edit B. |
| `c_branch_b_default_02` | C startup failed: uninitialized optional ROS array parameter. Declare a dynamically typed empty default. |
| `c_branch_b_default_03` | Runtime failed after movement: a frontier cleanup helper still used a standalone import. Fix package-relative import; retain verified-stop failure result and logs. |
| `c_branch_b_default_04` | Early end after two inactive-server goal rejections and a TF abort. The simple harness termination predicate said passed, but this is **not accepted as meaningful exploration validation**. Add asynchronous ACTIVE lifecycle readiness checks. |
| `c_branch_b_default_05` | Useful exploration passed. Later adapter safety changes added edge-triggered health events and explicit stop/timeout logging, so run 06 verifies the final version. |

There are eight retained live attempts: four accepted protocol runs (05, 06,
MVP, fault), and four startup/failure/insufficient-exploration attempts. The final
required three-test sequence passed 3/3. No failed attempt was overwritten.
Some older simulator shutdown logs include Gazebo termination errors; these
remain separate from the recorded C stop and mission outcomes.

## Parameter and source provenance

- B runtime: `f688e69248e4e1028f13c06395b59ae8b329467d`.
- A live vision: `6306b80a61f9e86d7f803a6d7b9be2dfcb774863`.
- Used SLAM file: B's installed `g13_localization/config/slam.yaml`, copied into
  each C run as `slam_params_used.yaml`; SHA256
  `82a98a92d71f0b91265bfcef85ce75e9384e2bda36c9005257d8f49fc3908027`.
  C's hash matches B recorder metadata in the final three runs.
- The single-EXIT and fault service queries confirm `restamp_tf=false`,
  `transform_timeout=0.2`, map interval 1.0 s, TF publish period 0.02 s, and
  `use_sim_time=true`. Historical C settings used `restamp_tf=true` and timeout
  2.0 s. No SLAM override was used in these tests.
- B's actual behavior server includes `spin: nav2_behaviors::Spin`, with maximum
  rotation 1.0 rad/s, minimum 0.4 and acceleration 3.2 rad/s². No B edit was needed.
- Full `ros2 param dump /slam_toolbox` returned an empty dictionary because
  `stack_size_to_use` is uninitialized. Those logs remain; the selected-parameter
  service probe avoids that unrelated parameter and records actual values.
- All 107 extracted teammate source files match their initial hashes. The 26
  original C files were compared: only target register, frontier import wiring
  and the mission-control package marker changed. `state_machine.py`,
  `strategies.py`, the old explorer, existing tests and `work_progress.md` match.
- All final runs used the same runtime implementation as the current source.
  Build artifacts and source manifests are in `06_experiments/mission_integration_20261124`.

## Implementation choices made by the assistant

These are implementation decisions, not attributed to the user as prior plans.

1. Install original modules under distinct package names using setuptools
   `package_dir` and normal colcon builds; change only frontier import wiring and
   package markers. No copied algorithm implementation or duplicate g13_interfaces.
2. SingleThreadedExecutor, one dispatch batch per timer, one serial frontier
   worker and one ordered output worker. Apply core priorities to simultaneous events.
3. Check four ACTIVE Nav2 lifecycle states as well as the three action servers;
   allow 90 simulation seconds for startup, outside the mission budget.
4. Give each path attempt 2 s, cap candidates at 3 and reserve two timer periods
   before the selection deadline. Defer rejected/failed goals with the existing selector.
5. Wait up to 6 s for a fresh map after navigation, asynchronously; arrival may
   begin the sweep meanwhile, but the next selection waits for the finish step.
6. Full-turn Spin with two timer periods of deadline margin; log failed sweeps
   and rely on the existing core timeout. Send no fabricated SWEEP_DONE.
7. Track submitted, accepted, cancelled and terminal actions separately; cancel
   late acceptances, prevent concurrent motions, and defer resumed sweeps behind STOP.
8. Require fresh source/receipt stamps and no odometry gap over 0.25 s during the
   measured dwell. Cancellation replies alone are insufficient. Apply the deadline
   exclusively and fail standalone STOP if it cannot be verified.
9. Edge-trigger health faults so persistent stale inputs cannot starve core TICK
   and cancellation receipts. Reject duplicate/old sensor stamps as freshness evidence.
10. Preserve invalid trust_id observations as possible candidates while never
    reading their default pose; reject mismatched/over-age observation stamps.
11. Use 3-D distance with fixed initial anchors for class_position; reject ambiguous
    overlaps, keep clusters on revisits, cap instance slots at per-class inventory
    counts, and never map them to inventory IDs.
12. Confirmation uses distinct post-start image stamps, maximum pairwise 3-D spread
    across **all** accepted samples, and their arithmetic mean. It does not cherry-pick
    an inlier subset. Use the latest image reference in CSV and retain all in logs.
13. Keep legacy integer register IDs/tests, add string metadata and JSON schema 2;
    CSV rejects legacy records lacking required metadata and exports IDs verbatim.
14. Preserve all run directories, raw events and failures. Export NumPy/PGM/YAML
    maps; green confirmed markers are text markers, separate from B previews.
15. Final completion additionally requires a verified stop. Preserve the core's
    original outcome separately if the adapter cannot prove stopping.
16. Keep Baseline as the only implemented runtime strategy; reject other names
    explicitly. Do not implement optional Proposed/shadow mode in this change.
17. Use B's documented copied single-EXIT fixture and explicit inventory subset;
    inject a six-second delivery dropout through an actual-image relay. End the
    bounded recovery test with a recorded operator shutdown after resumed motion.
18. Execute B's CRLF launcher from normalized text without changing its file.
    Install missing WSL colcon/xvfb/xauth prerequisites; use headless Gazebo and
    isolated domains/partitions. Retain exact commands in each test context.
19. Record `seed=null`, `seed_controlled=false`, and the requested C seed separately:
    the supplied B launcher does not expose controlled simulation seeding. Earlier
    runs 03–05 recorded seed 0 as metadata only; they were not seeded experiments.
20. Compare historical branch coverage offline with explicit timing/configuration
    caveats. Keep the B default SLAM configuration despite observed TF failures;
    support an explicit shared-file override without silently changing conditions.

## Open questions and limitations

- **Group identity decision:** one sign per class, visual IDs, or offline matching
  in B's evaluator. No selected policy beyond the user's current two-mode rules.
- Fixed-anchor class_position clustering has no retirement/splitting/relocalization
  policy. Spurious unconfirmed clusters can consume quota; close same-class boards
  can be ambiguous. Repeated-class live validation is still needed.
- Association radius, evidence spread, freshness limits and other pilot parameters
  are not frozen. Which shared SLAM configuration and controlled seeds should be
  used for formal comparisons remains undecided; TF error 102 is still observed.
- Sweep failure has no dedicated core event; sweep and selection timeouts consume
  recovery attempts. The core was deliberately left unchanged.
- A handles one accepted configured-class sign per frame at at most one publication
  per real second; its fixed ID is not visually decoded. This MVP does not validate
  original-map multi-sign recognition or independent target-position accuracy.
- External shutdown while `/clock` is paused/absent waits for simulation ticks.
  Resume the clock to finish the measured stop; the harness wall guard can force
  process cleanup but does not prove stopping. Clock reversal requires a new run.
- Live loop/blocked tests, wheel-error/scan-dropout tests, multi-class-position
  missions and optional Proposed shadow mode were not performed in this scope.

The executable package README and this report contain the full implementation
choices; the authoritative evidence is the retained JSONL/CSV/log data.
