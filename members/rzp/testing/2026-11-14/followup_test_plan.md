# Follow-up integration test plan

## Common setup

Use one simulator and one odometry/TF owner. Record A/B/C and detector commit hashes, Ubuntu/ROS versions, layout, initial pose, parameters, goal tolerances, detection gates and software configuration. Allocate a unique run ID for every trial. Keep failures and original timestamps. Agree numerical thresholds before execution; the current short run does not define them.

Record raw detection (including image_ref and acquisition stamp), B mapped observation, C association/confirmation, navigation action state, /clock, commanded velocity and fresh measured velocity. Independently align ground truth when evaluating position error. Do not use ground truth in live control.

## P1 — Repeated observation of one physical sign

Dependency: real detector and C confirmation/association available; surveyed sign inventory and identity policy agreed.

1. Start with zero confirmed targets; observe one sign across multiple frames.
2. Wait for the agreed confirmation rule; record its final identity and map position.
3. Move away until the sign is out of view, then revisit from another viewpoint.
4. Compare raw detections, mapped observations and final confirmed records.

Expected: repeated observations are allowed, but final unique count remains one and marker identity stays stable. Preserve all frames; do not manually delete duplicate records. Measure duplicate-confirmation count, missed confirmation and association changes. If two physical same-class signs exist, run a separate test proving they remain distinct.

## P2 — In-map unreachable goal

Dependency: verified inaccessible goal inside current map bounds and agreed recovery limits. This extends the completed outside-bounds case.

1. Select an obstacle-separated/inaccessible location from the actual occupancy map without modifying truth to help planning.
2. Send the goal and record acceptance, planning errors, retries and any recovery motion.
3. Observe failure or agreed deadline; verify no false success and no endless retries.
4. Verify fresh measured speed remains below agreed linear/angular thresholds for the agreed dwell time.
5. Send a reachable goal requiring actual movement to verify useful recovery.

Evidence: goal and map, action log, simulation timestamps, commands, measured velocities, retry count and terminal reason. A terminal ABORTED alone does not establish physical stopping.

## P3 — Mission timeout

Dependency: integrated C mission timer and cancellation/stopping logic.

1. Predeclare a deliberately short budget T in simulation seconds, with tolerance delta and a feasible moving target.
2. Start the complete mission and record its start /clock timestamp.
3. At T, check that C enters the agreed TIMEOUT/incomplete state, cancels the goal and retains missing target information.
4. Verify goal cancellation acknowledgement and fresh measured stop using declared thresholds/dwell.
5. Repeat with a pause/unpause interval; paused simulation time must not consume the simulation-time budget.

Do not substitute shell `timeout` killing a ROS CLI client: that does not prove the robot's action or mission was cancelled. Report elapsed simulation time, cancellation/stop latency, terminal state and unconfirmed targets.

## P4 — Missing/stale transform and image

The completed synthetic smoke test verifies B rejects missing image-time TF. Extend it through C: inject an over-age detection, missing TF and invalid pose in an isolated domain; verify no new confirmed target. Freeze maximum image age and TF wait limit. Do not silently use the latest TF for an older image.

## P5 — Displays and evidence quality

Capture RViz screenshots at known simulation times with map, robot, planned path and confirmed-target markers. Check marker frame, class and stable identity. Reproduce the shader error separately and determine visible impact. Check recorder shutdown status, missing map poses, timestamp monotonicity, file flushes and unique run IDs.

## P6 — Later comparative experiments

After end-to-end integration, freeze layouts, starts/seeds, perception, B parameters, strategy definitions, sensing, stopping and recovery. Run both strategies under matched conditions and enough predeclared repetitions. Report all attempts, failures and timeouts. Compare mission completion, target correctness/duplicates, path length, simulation duration and independently defined coverage/position error. Do not pool synthetic tests or the current four selected action checks as experimental success-rate observations.

## Result record for each case

Record: test ID; owner; run ID; commits; configuration; start/end simulation time; expected condition; actual condition; PASS/FAIL/BLOCKED/NOT RUN; evidence paths; remaining issue; next action. PASS requires retained evidence for every stated acceptance condition.
