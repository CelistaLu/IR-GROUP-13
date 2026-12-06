# Cleanup efficiency optimisation and retest on two maps

Date: 2026-11-14 (Europe/London). The user asked to reduce low-gain long-distance back-and-forth while keeping the safety distance and coverage, and to show the process in Gazebo/RViz; no mission state machine or two strategies, and update this round's log.

This round completed one version of a shared cleanup improvement and ran three full simulations. The obstacle map clearly improved this time, but on the loop map coverage dropped and the long return trip reappeared, so **the full acceptance condition of "every run keeps indoor coverage and reduces back-and-forth" is not yet met**. This version cannot be claimed directly as the final frozen experiment version. All results are kept; worse runs were not selectively deleted.

## Changes

1. Nearest first: cleanup candidates within 3 m along a known safe path are handled first, and within the same tier they are still sorted by information gain/distance. Distant candidates are kept rather than deleted outright, so chances to add coverage are not lost.
2. On-the-way cleanup: after the current navigation finishes, if the next ordinary goal is at least 4 m away, nearby unknown cells along known walls can be observed first. The path to the cleanup point is at most 3 m; computed on the online safety grid, the estimated detour relative to the original next goal is at most 1 m. This value is an estimate on the map at the time, not a promise about actual total travel.
3. At most 2 on-the-way cleanups, counted towards the existing total cap of 6; each neighbourhood is tried only once, and there is no switching while an active navigation goal is under way. After normal exploration produces at least 0.20 m² of new local evidence, the consecutive no-gain cleanup count can be reset, while the total count and neighbourhood memory are kept.
4. Added the `opportunistic` log field, an end-phase cleanup snapshot, and statistics of all cleanup travel and low-gain long return trips, to avoid counting only the end phase and missing cleanups that happened earlier.

The 0.23 m traversal clearance, 0.35 m cleanup-point obstacle clearance, 1.5 m visibility range, conservative ray checks, Nav2 configuration and TF fix are unchanged. All selections read only the online map and observation records; ground truth enters only the offline evaluation. Target detection, a separate mission state machine and the two strategies are not implemented.

Implementation: [candidate generation and path constraints](../../03_src/frontiers/frontier_cleanup.py), [shared selector](../../03_src/frontiers/frontier_selector.py), [test loop](../../03_src/frontiers/baseline_explorer.py), [statistics](../../03_src/frontiers/evaluate_efficiency.py). Reproduction notes are in the [README](../../03_src/frontiers/README.md).

## Unified conditions and all results

Each run rebuilds the map from world `(-4.5,0)`, with a 600 s wall-clock budget and a 60 s goal limit. The two loop-map runs use the same optimised code and parameters; the second is a repeat validation added because coverage dropped in the first. Random seeds were not explicitly fixed, and each historical comparison has only one run; these are descriptive pilots and cannot provide statistical significance or stability guarantees.

Coverage follows the previous round's measure of fixed spawn alignment, a 0.05 m grid and scene collision geometry, excluding the enclosed central island and obstacles; fitted registration was not used to replace the formal metric. "Reachable centre coverage" does not mean that all wall-adjacent cells are known.

| Metric | Loop, old version | Loop, optimised run 1 | Loop, optimised run 2 | Obstacles, old version | Obstacles, optimised |
|---|---:|---:|---:|---:|---:|
| Indoor coverage | 99.9637% | 99.5317% | 99.8657% | 99.0996% | 99.2565% |
| Reachable centre coverage | 100% | 100% | 100% | 100% | 100% |
| Total travel | 43.13 m | 44.75 m | 56.70 m | 84.19 m | 62.41 m |
| Total cleanup travel | 12.03 m | 2.84 m | 19.36 m | 33.27 m | 12.96 m |
| Number of low-gain long-distance cleanups | 1 | 0 | 1 | 3 | 1 |
| Share of repeated path segments | 18.08% | 16.80% | 22.98% | 42.13% | 24.91% |
| Time to the stop decision | 235.59 s | 225.92 s | 258.15 s | 368.89 s | 383.17 s |
| Navigations succeeded / sent | 13/13 | 15/15 | 16/16 | 18/18 | 18/18 |
| Cleanup goals (of which on the way) | 1 (0) | 2 (2) | 6 (2) | 6 (0) | 6 (2) |
| Ground-truth pose RMSE | 5.02 cm | 6.72 cm | 3.58 cm | 4.48 cm | 2.92 cm |
| Minimum centre-to-obstacle clearance in ground-truth samples | 27.91 cm | 27.18 cm | 30.57 cm | 27.79 cm | 31.06 cm |

Definition of low-gain long-distance cleanup: actual cleanup travel at least 5 m and new local known area below 0.12 m². Repeated routes still use the original measure of a 0.25 m grid with re-entry at least 5 s later, including necessary return trips, which is not the same as inefficiency. Total cleanup travel includes on-the-way and end-phase cleanup and must not be mixed up with end-phase-only travel.

None of this round's three runs had a final navigation failure, cancellation or overlapping active goals; the end velocity was zero in all of them. The safety clearance is the centre distance from separate ground-truth sample points to static colliders; none of the three runs had a sample below 0.23 m. This is not a proof of collision-free continuous body sweep.

## What worked and what is still unresolved

On the obstacle map, cleanup travel dropped by about 61.1% and total travel by about 25.9% this time, low-gain long return trips went 3→1, and indoor coverage rose by about 0.157 percentage points. But time increased by about 14.3 s; the log has 8 controller `Failed to make progress` messages, after which Nav2 recovered and eventually arrived, so "shorter path" cannot be written up as "always less time".

In loop-map run 1, cleanup travel dropped, but total travel increased by about 1.62 m and indoor coverage fell by about 0.432 percentage points. In run 2 both total and cleanup travel increased, and there was still one cleanup of about 13.47 m that gained only about 0.0525 m² of local information. Keeping distant candidates helps further observation, but it also means that plain "nearest first" cannot prevent the return trip when only distant low-gain candidates are left at the end.

The remaining unknown areas in the two loop-map runs were 0.3225 / 0.0925 m², all within 10 cm of a real obstacle boundary, with maximum distances of about 9.42 / 1.42 cm; the unknown area in the reachable centre region was zero in both. The first run's pose offset and coverage difference were diagnosed separately: after correcting with the end-phase ground-truth translation error, the diagnostic coverage was even lower, so the drop cannot simply be attributed to a global translation. The formal coverage measure was not changed, ground truth was not injected into the online map, and unknown cells were not forcibly filled as free.

No TF extrapolation errors were detected during navigation in the three runs. The first loop-map run still had 1440 `worldToMap failed` lines; other anomalies are kept as in the original logs, see each run's `scene_diagnostics.json`. These issues were not ignored just because the final goals succeeded.

Current conclusion: the safety parameters and sampled clearance satisfy the original constraints, and reachable-area coverage stays at 100%; the obstacle map's efficiency improved this time. The loop map's strict indoor coverage and return-trip stability still do not pass. Setting a stronger long-distance gain threshold would involve the trade-off of whether to accept a very small residual of wall-adjacent cells; this round has asked the user to clarify the coverage acceptance criterion, and has not treated the default option as already agreed by the user. The goal-discarding rule that depends on that answer has not been implemented yet.

## Validation and evidence

36 checks passed, including 6 new ones: small nearby gains first while keeping distant fallbacks, the on-the-way detour limit, not passing through disconnected regions, handling only unknown edges close to known walls, the on-the-way count cap not blocking normal exploration, and replay of the previous round's obstacle map with the original safety distance. Source and parameters did not change between the three runs; see the [snapshot and SHA256](cleanup_efficiency_inputs/sha256.json), [validation protocol](cleanup_efficiency_inputs/protocol.json), and [full machine-readable comparison](cleanup_efficiency_comparison.json).

- Loop run 1: [run](efficient_loop/run.json), [metrics](efficient_loop/final_layout_evaluation.json), [trajectory plot](efficient_loop/final_layout.png), [ground truth](efficient_loop_truth.jsonl), [stop velocity](efficient_loop/stopped_velocity.json), [anomaly records](efficient_loop/scene_diagnostics.json), [translation diagnosis](efficient_loop/alignment_diagnostic.json).
- Obstacles: [run](efficient_obstacles/run.json), [metrics](efficient_obstacles/final_layout_evaluation.json), [trajectory plot](efficient_obstacles/final_layout.png), [ground truth](efficient_obstacles_truth.jsonl), [stop velocity](efficient_obstacles/stopped_velocity.json), [anomaly records](efficient_obstacles/scene_diagnostics.json).
- Loop run 2: [run](efficient_loop_repeat/run.json), [metrics](efficient_loop_repeat/final_layout_evaluation.json), [trajectory plot](efficient_loop_repeat/final_layout.png), [ground truth](efficient_loop_repeat_truth.jsonl), [stop velocity](efficient_loop_repeat/stopped_velocity.json), [anomaly records](efficient_loop_repeat/scene_diagnostics.json).
- Historical comparison and its raw results: [previous round's report](two_layouts_validation.md).

Gazebo/RViz showed all three runs, and the loop-map window was kept at the end; exploration has ended, the robot has stopped, and ground-truth recording has stopped. This round is local simulation validation only.
