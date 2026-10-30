# Testing responsibility and acceptance

| Level | Owner | Evidence |
|---|---|---|
| Vision and navigation | A | Distance/viewpoint/negative images, pose quality, goal arrival/cancel/failure |
| Odometry and transforms | B | Straight/turn/arc, one perturbation, stale/missing TF, known coordinate fixtures |
| Strategies and mission | C | State transitions, duplicates, confirmation timeout, completion and every stop reason |
| Integration and reproducibility | D coordinates | Fresh startup/reset, sensors/clock, log validation; module owners fix failures |
| Formal paired experiments | All four | Frozen settings, actual seeded noise, paired IDs, complete logs including failures |

Current automated checks cover scaffold structure and offline log bookkeeping only.
The ROS build workflow is supplied but must run in the target repository before its
status can be reported as passing. No end-to-end simulation has run in this environment.

Required integration cases: one valid sign; repeated sign; required sign missing;
invalid/stale transform; camera interruption; unreachable frontier; navigation cancel;
time budget; stalls; recovery exhaustion. Record expected and actual behavior.

For a final stop, record t_trigger and t_stopped using simulation time. t_stopped is the
end of the agreed continuous dwell interval with both measured absolute speeds below
their tolerances. C logs the reason, A/C stop motion, B verifies data, D summarises latency.
Cancellation requests alone are not proof the robot stopped. This is a system check,
not a new primary research comparison.
