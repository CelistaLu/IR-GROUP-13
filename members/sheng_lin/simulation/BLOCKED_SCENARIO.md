# Underground Blocked Scenario
Test date: 2026-11-15. Environment: ROS 2 Jazzy, Ubuntu VM.
Start: `bash scripts/start_blocked.sh` (live SLAM).
Saved map: `maps/underground_blocked_v1.yaml`.
World coordinates must not be used directly as SLAM map coordinates.

- Lower ring blocked: upper detour succeeded, 55 s, 0 recoveries.
- Northern approach: reached, 7 s, 0 recoveries.
- Northern VALVE at world (0, 5.1): physically isolated by collision geometry.
- Branch clear width: 2.24 m; barrier width: 2.56 m, overlapping both walls.
- Nav2 no-path rejection for a known-free VALVE goal was not tested.
- Unknown-space rejection is not evidence of effective blockage.
- Rubble passage traversal: reached, 17 s, 0 recoveries.
- Static checks passed; original world content preserved.
