# Shared frontier optimisation and validation

Date: 2026-11-14 (Europe/London). This round covers shared candidate generation, scoring, visit memory and sequential exploration validation; the mission state machine, the Baseline/Proposed strategy modules, visual detection and target registration integration were not implemented.

## Problem and implementation

There was reproducible evidence of the earlier stall at the start: live_demo_20261114_01 still had 3 groups of reachable frontiers at the end, but the single representative point kept for each group was within 0.25 m of the robot and was filtered out later. The new implementation first constrains goal distance, then generates several spatially spread approach points for each group. A replay test of the real stalled map finds goals at least 0.65 m away; both new simulations started autonomously from the spawn point without a manually specified first navigation.

New in the shared FrontierSelector interface:

- At most 12 approach points per group; known-free-space connectivity, 0.23 m wall clearance and a 0.65 m minimum goal distance are checked first.
- Visible unknown area is estimated with 72 rays in a 1.5 m window, with rays cut off by known obstacles; it is scored together with travel cost. This is only an occupancy-grid heuristic, not the real sensor information gain, and uses neither signs nor scene ground truth.
- Visits are recorded in map coordinates, and new local known area is measured with a 0.1 m fixed-coordinate probe, adapting to map growth and origin moves. A whole-map coordinate correction may still affect the estimate.
- Recent goals get a 30 s cooldown; past visits are continuously down-weighted, and nearby goals are filtered after two cumulative low-gain visits; the old penalty is lifted when at least 0.20 m² of new local evidence appears. Going to other branches through a shared corridor is not forbidden.
- After a goal ends, the selector waits at most 6 s for a map update. Without a valid new map the gain is recorded as null, so an unknown gain is not mistakenly recorded as zero.
- The run record saves the shared parameters, each goal's estimated gain, actual local growth, navigation result and travel. A new point is still selected only after the goal arrives/fails/times out.

Later, both strategies will call the same FrontierSelector and FrontierSettings; each experiment builds its own memory. Proposed's mid-course reassessment and switching should be decided by the future strategy module, and must not use a different score. Parameters need to be frozen with pilots before the formal experiments.

## Validation results

17 automated tests passed, including the old safety/reachability tests, wall occlusion, consistency of visit evidence after map growth, nearby-point substitution, cooldown retry, persistence of low-gain history/release by new evidence, a missing map update not counting as zero gain, and replay of the real stalled map.

| Metric | Successful record before the change, frontier_tf_margin2 | Final version, shared_frontier2 |
|---|---:|---:|
| Time to natural end | 264.98 s | 190.50 s |
| Total odometry travel | 42.88 m | 21.20 m |
| Navigation goals | 18 succeeded / 18 | 8 succeeded, 1 timed out and cancelled / 9 |
| TF navigation errors | 0 | 0 |
| Overlapping active goals | 0 | 0 |
| Known coverage of the area reachable by the robot centre | 100% | 100% |
| Known coverage of all indoor area | 99.82% | 99.26% |
| Indoor residual unknown area | 0.0375 m² | 0.1525 m² |
| Localization RMSE | 2.73 cm | 2.74 cm |
| Share of the route passing through cells again | 64.45% | 25.78% |
| Number of goals within 0.65 m of an earlier goal | 8 | 0 |

The final version travelled about 50.6% less and took about 28.1% less total time; this is a descriptive comparison between an existing old record and this round's record, not a formal paired experiment with fixed measurement-noise seeds. The graphical client settings and system load during the runs were also not exactly the same; these ratios cannot be generalised into an algorithmic guarantee. Coverage dropped slightly, with the residual along the walls; no part of the reachable centre region as defined in this evaluation was missed.

All 8 successful visits in the final version had at least 0.12 m² of new local known area. One goal timed out and was cancelled after 60 s, the cancellation was acknowledged, and the run continued with other goals; this failed visit added no local information, is not hidden, and means one cannot claim "no inefficient behaviour at all". The cause has not been fully located, and the log shows no evidence of a TF extrapolation fault. The run finally stopped naturally after raw_frontier=0 in three different map callbacks; it did not use up the 600 s budget. After the end, a single /odom sample showed all linear and angular velocities at zero.

Localization accuracy comes from 186 samples matched to Gazebo ground truth within 0.3 simulated seconds, with a maximum position error of 7.62 cm; the 95th percentile of the observed-wall error is 5.59 cm. Fixed spawn alignment world_x=map_x-2, world_y=map_y, without fitting. Ground truth is used only for independent evaluation.

## Metric definitions and limits

Coverage rasterises the wall geometry of A's scene on a 0.05 m grid, with the enclosed indoor free region containing the spawn point as the denominator; the reachable centre region additionally requires at least 0.23 m from walls and connectivity with the start point. Map coordinate errors and grid alignment affect small wall-adjacent patches; no frontier in the algorithm's map does not mean every real point in space has been observed.

Share of the route passing through cells again: the roughly 1 Hz SLAM trajectory is interpolated, and travel is counted on a 0.25 m grid with at least 5 s between two entries. This includes necessary back-and-forth and cannot directly be called an "ineffective repetition rate". The local low-gain metric is judged only on completed visits that received a valid new map, with a threshold of 0.12 m² new; old runs have no such record, so the data are null, not zero.

The first full trial run shared_frontier1 is also kept: ended naturally at 186.02 s, 25.06 m, 8 succeeded and 1 timed out and cancelled, reachable centre coverage 100%, indoor 98.93%. That run revealed the recording issue of "a missing map update recorded as zero gain", which was fixed before running the final version. Its GUI-less ground-truth subscription received no messages, so that run's localization RMSE cannot be reported; the zero travel in the empty ground-truth file does not mean the robot did not move. The final version restored the test setup with the Gazebo client, and ground truth was recorded normally.

## Files and reproduction

- [Shared module](../../03_src/frontiers/frontier_selector.py), [candidate generation](../../03_src/frontiers/frontier_core.py), [run instructions and interfaces](../../03_src/frontiers/README.md)
- [Final run record](shared_frontier2/run.json), [accuracy and navigation metrics](shared_frontier2/evaluation.json), [coverage](shared_frontier2/final_coverage.json), [route metrics](shared_frontier2/efficiency.json)
- [Trajectory and map image](shared_frontier2/validation.png), [coverage map](shared_frontier2/final_coverage.png)
- [Actual TF parameters](shared_frontier2/parameters.json), [source hashes](shared_frontier2/source_hashes.json). The run directory also stores copies of the core, selector, runner and TF configuration at the time, and the console/simulation logs.
- [First trial run](shared_frontier1/run.json), [recomputed metrics of the old version](frontier_tf_margin2/efficiency.json)

The validation commands used the README's separate scene entry point with domains 93/94, the final domain 94 with GZ_PARTITION=ir_shared_frontier2; the sequential test parameters were --budget 600 --goal-timeout 60. Goals were never sent in parallel to the same robot, and the original domain-88 demo scene on display was not modified. This round's separate scenes were shut down after validation.
