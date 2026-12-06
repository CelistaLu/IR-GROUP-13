# Safe cleanup exploration and coverage validation

Date: 2026-11-14 (Europe/London). This round only used background operations, with no desktop control. It changed the cleanup viewpoint generation and bounded stopping of the shared frontier module; the mission state machine, the two strategies and visual detection were not implemented. TF, SLAM resolution and Nav2 control parameters were not changed.

## Why coverage dropped

The original demo optimized_live_20261114_01 ended with 5 goals, indoor coverage 97.9798%, and 0.415 m² remaining unknown in the geometric reference. An offline check found:

- 31 online free/unknown boundary cells formed 9 groups only 0.05–0.15 m from known obstacles, and all were removed by the original 0.23 m boundary filter. This filter conflated "the boundary cell is not suitable for the robot to stand on" with "it cannot be observed safely from a distance".
- Of the gap in the geometric reference, 0.4075 m² is within 0.10 m of a real wall and all 0.415 m² within 0.23 m; the reachable centre area was already 100% covered. There is no evidence that a whole room or passage was missed.
- Only 0.035 m² of the gap lies directly on the online map's free/unknown boundary. The rest may include SLAM wall-line deviation, occlusion and rasterisation/fixed-spawn-alignment differences, and cannot all be called missed scanning that could be removed by moving along the walls. Scene ground truth was used only for this analysis and did not enter navigation decisions.

## Implementation

Added frontier_cleanup.py, which generates cleanup candidates when there are zero ordinary frontier clusters:

1. Unknown cells are objects to observe, not robot navigation endpoints. Candidates must be in known free space, connected at the original 0.23 m clearance; the candidate itself must be at least 0.35 m from known obstacles and at least 0.65 m from the current robot.
2. The line of sight to the unknown edge is checked within 1.5 m. A supercover grid check requires every cell before the endpoint to be known free, including the cells on both sides when crossing diagonally, to prevent lines of sight passing through walls/diagonal gaps.
3. Points are chosen by visible unknown area and known travel distance, and navigated to only after a Nav2 planning recheck. The ordinary exploration score and the rule of keeping the active goal are retained.
4. At most 6 cleanup points are tried, at most once per 0.8 m neighbourhood; cleanup stops after two consecutive failures, a missing new map, or a new local area below 0.01 m². With no candidates, three different map updates are rechecked before ending.
5. Local cleanup evidence uses a 0.05 m probe, while ordinary visit memory still uses 0.1 m; the log marks kind=cleanup and saves the pre_cleanup map. The shared interface remains available for future shared use by Baseline/Proposed and contains no mid-course switching strategy.

The safety distance was not reduced, unknown cells were not forcibly filled, and known scene coordinates were not used to generate goals. Planning filters and sampled actual trajectory validation are not a formal proof of continuous motion safety in arbitrary environments.

## Direct cleanup comparison in the same original scene

The run continued on the already stopped map in the original domain 95, sharing the same SLAM session before and after. The first integration threw an exception because the logging function parameter name kind clashed with the new candidate field; the goal cancellation was acknowledged and the recorded odometry movement was 0. After the fix, it was saved separately as cleanup_resume2 and validated again; the exception record is kept in cleanup_resume.

| Metric | Before cleanup | After cleanup |
|---|---:|---:|
| Indoor coverage | 97.9798% | 98.6126% |
| Indoor unknown area | 0.4150 m² | 0.2850 m² |
| Geometric unknown area directly adjacent to online free cells | 0.0350 m² | 0 |
| Reachable centre area coverage | 100% | 100% |
| Online raw frontier cells | 31 | 1 |

This reduced unknown area by 0.1300 m², about 31.3% of the original gap, an improvement of 0.633 percentage points. 2/2 cleanup goals succeeded, with no cancellations and no overlapping active goals; the extra travel was 13.57 m, about 76.90 s, including waiting for map updates and the final recheck. The original exploration of 18.37 m plus cleanup gives about 31.94 m; one cannot report only the coverage gain and hide the extra back-and-forth.

The minimum robot-centre-to-wall distance in 294 Gazebo ground-truth samples was 0.3789 m, and no sample fell below the original 0.23 m traversal threshold; this metric only includes scene walls and is not proof of a continuously swept robot body. The RMSE of 75 time-matched poses is 2.43 cm. After the end, all of the remaining 0.285 m² lies within 0.10 m of a real wall, and the online map has no selectable safe cleanup point; this cannot be used to claim strict 100% whole-map coverage.

The coverage change includes updates of the whole SLAM map during cleanup, so the 0.13 m² in the geometric reference cannot be equated entirely with the local probe gains at the two endpoints. The reference evaluation still uses fixed spawn alignment without fitting.

## Full retest from the spawn point

A separate background scene without windows: domain 96, GZ_PARTITION=ir_cleanup_full1, budget 600 s, 60 s per goal. Results are stored in cleanup_full1.

- Ended naturally at 147.12 s after 20.68 m of travel; 9/9 navigations succeeded, 0 cancellations, 0 overlapping active goals, TF extrapolation error log count 0.
- Reachable centre area coverage 100%, indoor coverage 98.6126%, 0.285 m² remaining. The percentage is the same as the cleanup result on the same map, but the distribution of the residual differs, so it cannot be treated as the same map.
- After ordinary exploration ended this time, the 4 raw frontier cells / 5 adjacent unknown cells had no candidate meeting the safe line-of-sight and distance limits, so no cleanup navigation was performed and the run ended after three rechecks. This shows that movement is not added unconditionally for cleanup; the evidence for cleanup gains comes from the same-map comparison in the previous section.
- Computed on a 0.25 m grid with re-entries at least 5 s apart, repeated path segments made up 32.13%. This includes necessary return trips; 1 of the 9 ordinary visits still had zero local gain, with about 0.82 m of extra travel, so one cannot claim that all inefficient behaviour has been eliminated.
- A single final /odom sample showed all linear and angular velocities at 0. No separate ground truth was recorded for the windowless retest; pose_rmse null and ground-truth travel 0 in evaluation.json mean no record, not that the robot did not move.

The overall coverage difference between this run and the historical demo is not a formal paired causal experiment with fixed seeds. The goal at this stage is functional and safety validation; formal experiments still need frozen shared parameters and unified layouts, start points, noise seeds and run conditions.

## Checks and files

26 automated tests passed, including the original regression, replay of a real residual map, safe goal spacing, wall/diagonal occlusion, not chasing outside unknown space in a fully known map, count and no-progress limits, and distance evaluation for rectangular/rotated walls. Initially, the strip positions of three synthetic tests still belonged to ordinary traversable frontiers; they passed after the test geometry was corrected. The logging name clash during the run was also fixed and verified by two actual runs.

- [Shared cleanup module](../../03_src/frontiers/frontier_cleanup.py), [shared selector](../../03_src/frontiers/frontier_selector.py), [run instructions](../../03_src/frontiers/README.md)
- [Same-map coverage before](cleanup_resume2/pre_cleanup_coverage.json), [coverage after](cleanup_resume2/final_coverage.json), [safety clearance](cleanup_resume2/clearance.json), [navigation accuracy](cleanup_resume2/evaluation.json)
- [Cleanup run record](cleanup_resume2/run.json), [cleanup trajectory plot](cleanup_resume2/validation.png), [coverage map after cleanup](cleanup_resume2/final_coverage.png)
- [Full run record](cleanup_full1/run.json), [full retest coverage](cleanup_full1/final_coverage.json), [route metrics](cleanup_full1/efficiency.json), [source hashes](cleanup_full1/source_hashes.json)
- [Kept exception record](cleanup_resume/run.json)

The separate background scene of the full retest has been shut down; the original domain-95 scene is kept, and the robot has finished cleanup. The run directories store the source, parameters, raw events and console logs at the time.
