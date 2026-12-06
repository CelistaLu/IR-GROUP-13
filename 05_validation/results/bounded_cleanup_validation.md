# Cleanup cost limits with acceptance by reachable-area coverage

Date: 2026-11-14 (Europe/London). The user confirmed the acceptance criterion as "the reachable area stays at 100%, and wall-adjacent coverage differences are reported truthfully". On top of the earlier nearest-first, on-the-way cleanup, this round adds cost limits and retests two maps from the spawn point with the same configuration. Both runs met this coverage criterion with no low-gain long-distance cleanup; the safety parameters were unchanged.

## New rules

- For cleanup that only observes unknown edges close to known obstacles, it is skipped when the expected gain is below 0.12 m² and the path is longer than 4 m.
- This wall-adjacent cleanup shares a 10 m travel budget, including on-the-way cleanup. After a visit or failure, the actual odometry increment is accumulated; the remaining budget is checked before the next goal is sent.
- Ordinary frontiers are not subject to these cost thresholds. A cleanup candidate that can see unknown cells at least 0.23 m from online known obstacles is marked `protects_open_unknown=true` and is likewise exempt from these two cost thresholds, conservatively keeping the chance to observe open unknown areas. This flag is an online estimate, not a reachability judgement made by reading ground truth.
- The safety-grid path length is checked first, then the path length returned by Nav2; rejection reasons are written to diagnostics or `cleanup_cost_rejected`. Replanning during navigation may make the actual distance exceed the estimate; 10 m is a budget checked at point selection and before sending a goal, not a forced emergency stop mid-way.
- The original 0.23 m traversal clearance, 0.35 m cleanup-point obstacle clearance, conservative line-of-sight check, cap of 6 total attempts, cap of 2 on-the-way cleanups, and the Nav2 and TF configuration are unchanged. Target detection, the mission state machine and the two strategies are not implemented.

The stop reason `cleanup_cost_limit` does not mean coverage is complete and must be evaluated independently. This round did not fill unknown cells as free, nor use ground truth to choose exploration goals.

Implementation: [shared selector](../../03_src/frontiers/frontier_selector.py), [candidate generation](../../03_src/frontiers/frontier_cleanup.py), [Nav2 path recheck and actual odometry](../../03_src/frontiers/baseline_explorer.py). Interfaces and reproduction commands are in the [README](../../03_src/frontiers/README.md).

## Results of this round

Both maps start online SLAM from world `(-4.5,0)`, with a 600 s wall-clock cap and a 60 s goal limit. Code and parameters were not changed between the two runs. Random seeds were not explicitly fixed, and each map was run once this round; this is a descriptive comparison from a pilot and is no performance guarantee for all runs or layouts.

| Metric | Loop map | Loop map with obstacles |
|---|---:|---:|
| Reachable centre area coverage | 100% | 100% |
| Indoor coverage (including floor along walls) | 99.7132% | 99.4134% |
| Indoor residual unknown area | 0.1975 m² | 0.3925 m² |
| Total travel | 41.99 m | 56.24 m |
| Total cleanup travel | 2.82 m | 6.02 m |
| Number of low-gain long-distance cleanups | 0 | 0 |
| Wall-clock time to the stop decision | 222.92 s | 271.02 s |
| Navigations succeeded / sent | 14 / 14 | 16 / 16 |
| Cleanup goals (of which on the way) | 2 (2) | 4 (2) |
| Final failures / cancellations / overlapping active goals | 0 / 0 / 0 | 0 / 0 / 0 |
| Share of repeated path segments | 11.51% | 28.55% |
| Ground-truth pose matched samples | 221 | 268 |
| Pose RMSE | 3.74 cm | 3.23 cm |
| Minimum centre-to-obstacle clearance in ground-truth samples | 28.22 cm | 32.37 cm |
| Share of ground-truth samples below 23 cm | 0% | 0% |
| Linear and angular velocity after the end | Both 0 | Both 0 |
| Stop reason | `frontiers_exhausted_after_cleanup` | `cleanup_cost_limit` |

Low-gain long-distance cleanup follows the previous round's definition: actual travel at least 5 m and new local known area below 0.12 m². The repeated-segment statistic includes necessary return trips and is not the same as waste. The safety result is the sampled centre distance and cannot be extended to a proof of collision-free continuous body sweep.

On the loop map the residual unknown area is at most about 1.77 cm from the reference obstacle boundary; on the obstacle map about 91.1% of the residual unknown area is within 10 cm of an obstacle boundary, with a maximum of about 12.03 cm. Neither has unknown cells in the reference reachable centre area. The coverage measure keeps fixed spawn alignment, a 0.05 m grid, and excludes the enclosed central island and static obstacles; "known" includes free and occupied cells and does not equal map classification accuracy.

## Comparison with earlier versions

| Cleanup travel | First validated version | Previous nearest-first/on-the-way cleanup | This round's cost-limited version |
|---|---:|---:|---:|
| Loop map | 12.03 m | 2.84 / 19.36 m (two runs) | 2.82 m |
| Obstacle map | 33.27 m | 12.96 m | 6.02 m |

Compared with the first records, the cleanup travel on the loop map and the obstacle map dropped by about 76.6% / 81.9% respectively; total travel went from 43.13 / 84.19 m to 41.99 / 56.24 m. Compared with the previous version, obstacle-map cleanup travel went 12.96→6.02 m, but its share of repeated segments rose from 24.91% to 28.55%; different metrics do not necessarily improve together, and one cannot report only the favourable ones.

Indoor coverage did not rise uniformly either: the loop map was initially 99.96% and is 99.71% this time, kept truthfully under the criterion the user confirmed; the obstacle map was initially 99.10% and is 99.41% this time. The reachable area was 100% in all these records. All worse results of the previous version are kept in the [historical report](cleanup_efficiency_validation.md), and the first version is in the [two-map report](two_layouts_validation.md).

At the end of the obstacle-map run, 7 candidates with unsuitable cost were filtered out; nearby observation was done first, and the run finally ended because of the cost limit with independent reachable coverage at 100%. The filtered count is the number in the same candidate set; repeated checks cannot be added up and interpreted as 21 different goals. At the end of the loop-map run there were no feasible cleanup candidates, so the end-phase cost filter was not triggered, and the change in that run's travel cannot be attributed entirely to the new thresholds.

In a separate replay of historical maps, two candidates on the previous version's loop map, about 13.15 / 13.75 m away with expected gains of about 0.02 m², were identified as wall-adjacent low-gain long trips and filtered out; see the [replay data](bounded_cleanup_inputs/historical_replay.json).

## Checks, anomalies and evidence

41 checks passed, including accumulation of the actual distance budget, protection of open unknown areas, ordinary exploration not being subject to cleanup cost limits, rejecting again when the Nav2 path is longer than the initial estimate, and replay of historical long trips. Two old replays originally required distant candidates to be kept unconditionally; under the user's new criterion they were changed to check that safe geometry is still kept and that low-gain distant observation can be skipped by the cost rule.

The parameter service confirmed that both maps actually loaded the same simulation time and TF fix. Neither map had TF extrapolation errors during navigation; the obstacle-map log still has 2500 `worldToMap failed` lines, which did not cause goal failures this time and are not written up as fixed. For the loop map's end velocity, the first 2 s subscription received no message; after a longer wait, 30 samples were received and confirmed zero velocity.

- [Unified conditions](bounded_cleanup_inputs/protocol.json), [source and parameter checks](bounded_cleanup_inputs/sha256.json), [full comparison of seven historical and current results](bounded_cleanup_comparison.json).
- Loop map: [run](bounded_loop/run.json), [coverage and accuracy metrics](bounded_loop/final_layout_evaluation.json), [efficiency](bounded_loop/efficiency.json), [ground truth](bounded_loop_truth.jsonl), [TF parameters](bounded_loop/tf_parameters.json), [stop velocity](bounded_loop/stopped_velocity.json), [log diagnostics](bounded_loop/scene_diagnostics.json).
- Obstacle map: [run](bounded_obstacles/run.json), [coverage and accuracy metrics](bounded_obstacles/final_layout_evaluation.json), [efficiency](bounded_obstacles/efficiency.json), [ground truth](bounded_obstacles_truth.jsonl), [TF parameters](bounded_obstacles/tf_parameters.json), [stop velocity](bounded_obstacles/stopped_velocity.json), [log diagnostics](bounded_obstacles/scene_diagnostics.json).

![Loop map coverage and trajectory](bounded_loop/final_layout.png)

![Obstacle map coverage and trajectory](bounded_obstacles/final_layout.png)

Both rounds were shown in Gazebo/RViz. The obstacle-map window was kept at the end; the explorer and ground-truth recording have ended and the robot has stopped. This round is local simulation validation; no physical robot was tested.
