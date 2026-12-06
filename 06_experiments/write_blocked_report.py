"""Build the local validation report from preserved measurements."""
import json
from pathlib import Path

c = Path(__file__).resolve().parents[1]
results = c / '05_validation/results'
folders = [results / f'blocked_20261118_run{i}' for i in (1,2)]
metrics = [json.loads((p/'exploration/final_layout_evaluation.json').read_text()) for p in folders]
audits = [json.loads((p/'diagnostics.json').read_text()) for p in folders]
protocol = json.loads((folders[0]/'inputs/protocol.json').read_text())
def pair(fn): return ' | '.join(str(fn(m,a)) for m,a in zip(metrics,audits))
rows = [
    ('Known coverage of the reachable centre region', lambda m,a: f"{m['reachable_center_known_fraction']:.4%}"),
    ('Share of the reachable centre region marked free', lambda m,a: f"{a['reachable_center_free_fraction']:.4%}"),
    ('Coverage of the indoor area connected to the spawn point (including along walls)', lambda m,a: f"{m['interior_known_fraction']:.4%}"),
    ('Residual unknown area in the reachable region', lambda m,a: f"{m['unknown_reachable_center_area_m2']:.4f} m²"),
    ('Indoor residual unknown area', lambda m,a: f"{m['interior_unknown_area_m2']:.4f} m²"),
    ('Time of the last pose sample (approximate run duration)', lambda m,a: f"{m['efficiency']['duration_s']:.2f} s"),
    ('Total odometry travel', lambda m,a: f"{m['efficiency']['odom_distance_m']:.2f} m"),
    ('Navigations succeeded / sent', lambda m,a: f"{m['goals_succeeded']} / {a['goals_sent']}"),
    ('Navigation failures / cancellations / overlapping active goals', lambda m,a: f"{m['goals_failed']} / {m['goals_cancelled']} / {m['overlapping_goals']}"),
    ('Cleanup travel', lambda m,a: f"{m['efficiency']['cleanup_travel_m']:.2f} m"),
    ('Share of repeated segments (including necessary return trips)', lambda m,a: f"{m['efficiency']['revisited_cell_distance_fraction']:.2%}"),
    ('Localization RMSE', lambda m,a: f"{m['pose_rmse_m']*100:.2f} cm"),
    ('Ground-truth pose matched samples', lambda m,a: m['matched_pose_samples']),
    ('P95 distance from observed occupied cells to collision surfaces', lambda m,a: f"{a['observed_occupied_to_collision_surface_p95_m']*100:.2f} cm"),
    ('Minimum centre-to-obstacle clearance in ground-truth samples', lambda m,a: f"{m['sampled_minimum_centre_clearance_m']*100:.2f} cm"),
    ('Share of ground-truth samples below 23 cm', lambda m,a: f"{m['sampled_fraction_below_0_23m']:.2%}"),
    ('TF transform anomaly log lines during navigation', lambda m,a: a['navigation_tf_exception_lines']),
    ('worldToMap error log lines', lambda m,a: a['world_to_map_error_lines']),
    ('Controller Failed to make progress log lines', lambda m,a: a['failed_progress_lines']),
    ('Velocity samples after stopping', lambda m,a: a['zero_speed_sample_count']),
    ('Maximum absolute linear / angular velocity after stopping', lambda m,a: f"{a['stopped_max_abs_linear']} / {a['stopped_max_abs_angular']}"),
    ('Stop reason', lambda m,a: f"`{m['termination']}`"),
]
table = '\n'.join(f'| {label} | {pair(fn)} |' for label,fn in rows)
text = f'''# Background frontier and SLAM validation in the half-sealed blocked scene

Date: 2026-11-18, Europe/London. The objects under test are the user's existing shared frontier module, the sequential Baseline test loop and the SLAM configuration; the mission state machine, target recognition and Proposed are not included.

## Conclusion

The blocked scene newly added on the A branch was downloaded, and two separate background tests starting from the spawn point were completed. The first run terminated early because of the safe-free-space check, with reachable coverage of only {metrics[0]['reachable_center_known_fraction']:.2%}; keeping that failure, a retest with the same code and parameters reached {metrics[1]['reachable_center_known_fraction']:.2%} reachable coverage, with stop reason `{metrics[1]['termination']}`. A single better result or the navigation goal success rate cannot be used to claim that exploration of the new scene passes reliably.

## Source and conditions

- Repository: [CelistaLu/IR-GROUP-13, features/A_simulation](https://github.com/CelistaLu/IR-GROUP-13/tree/features/A_simulation). Downloaded commit: `{protocol['commit']}`.
- Separate download directory: `sheng_lin/A_simulation_20261118`; the old local adaptation in `sheng_lin/simulation` is kept.
- Scene: `members/sheng_lin/simulation/config/underground_blocked.sdf.xacro`; spawn world coordinates `(-4.5,0)`, yaw=0.
- 600 s wall-clock budget, 60 s per goal, 0.23 m traversal clearance, 0.35 m cleanup-point clearance; all existing frontier parameters unchanged.
- Online SLAM: `frontier_nav_tf.yaml`, restamp_tf=true, transform_timeout=2.0, MPPI transform_tolerance=0.5; verified through the parameter service during the run.
- `headless:=True`, `use_rviz:=False`; no Gazebo GUI or RViz was opened and no desktop operations were performed. ROS_DOMAIN_ID=108, with a separate GZ_PARTITION per run.
- To record ground truth offline, the SceneBroadcaster plugin was kept in a test-only copy of the world; the original repository disables it in headless mode. Collision/visual geometry was not changed, and the original scene was not modified. Ground truth is for evaluation only and is not read by the exploration node.
- Random seeds were not fixed, and the two runs do not form a formal paired experiment. The retest was added after the anomaly in the first run; the first run was not discarded, and the algorithm was not tuned for the new map.
- Before the simulations, all 41 existing frontier unit tests passed; SHA256 rechecks of source and parameters showed no change between the two runs.

## Map and coverage measure

The new scene is not an infinite map with an open outer boundary; the perimeter is still closed and the internal passages are partly blocked. The new blocked_ring seals off the lower loop, blocked_north_branch isolates the north valve, and partial_rubble leaves a narrow passage. Static collision geometry totals 49 model/collision records.

Reference areas use a 0.05 m grid: indoor floor connected to the spawn point 62.2025 m²; after filtering by the 0.23 m obstacle clearance, the area reachable by the robot centre is 44.9475 m². The enclosed central island, colliders and the isolated north area are not counted in the reachable denominator. The north VALVE at world `(0,5.1)` is unreachable by a geometric connectivity check; reachable coverage must not be judged insufficient because it was not explored, nor can the recognition task be claimed complete because of it.

Known coverage includes known free and occupied cells; the share of the reachable area classified as free is listed separately. Fixed spawn registration `world_x=map_x-4.5, world_y=map_y`, without fitting to correct offsets; ground-truth poses are matched by simulation time with a maximum time difference of 0.3 s. The occupied-cell surface error is a one-way observed error and does not represent accuracy in unscanned areas; the safety metric is discrete centre sampling, not a continuous body collision proof.

## Measured results

| Metric | First run | Retest |
| --- | ---: | ---: |
{table}

Note on the time measure: `elapsed_stop_s` in the old `evaluate_layout.py` actually takes the time of the last event, not the strict program exit time. The retest's last visit event was at 313.665 s, after which about 35 s of no-candidate rechecks were still performed; this table uses the last pose sample time of about 349.69 s as the run duration, and 313.665 s must not be reported as the end time.

When the retest stopped, there was still a small cluster of 3 safe boundary cells, but it had no usable approach point, so the run finally ended at the no-candidate/no-progress limit. Independent evaluation shows that the shares of the reference reachable region that are known and classified as free are both 100%; the remaining 0.8275 m² of unknown area lies along the walls, at most about 0.178 m from reference obstacles. This result does not mean that every cell is known or that the sign recognition task is complete. The retest log also has 4 controller no-progress errors, and all goals eventually succeeded, so 15/15 cannot be written up as a run entirely free of anomalies.

## Diagnosis of the early termination

The first run stopped with `robot_not_in_safe_free_space`, not normal frontier exhaustion. The last logged pose is about map `(3.868,-2.689)`, world `(-0.632,-2.689)`; replaying the final map, the cell value there is 0 (free), but the online obstacle clearance is about 0.22361 m, below 0.23 m. The nearest safe cell meeting the clearance is about 0.035 m from the last pose. When the connected start cell does not meet the safety condition, the code exits directly without waiting for re-observation or invoking recovery. This explains why the run could stop early even after reaching a goal.

The replay above uses the last sampled pose and the final map, not a strictly synchronised snapshot of the termination decision; it is therefore supporting diagnosis, and not all of the difference is attributed to a single cause. The minimum centre clearance in the first run's separate ground-truth samples was about 0.29554 m, showing a difference between the online grid clearance and the real geometric clearance. Do not remove the warning by lowering the safety threshold or forcibly filling unknown cells as free.

The first run also had one navigation failure with error=102, corresponding to two log lines of controller TF extrapolation anomalies, after which exploration continued. The existing TF configuration still cannot guarantee zero anomalies in this new scene.

## Suggested follow-up

Prioritise a bounded re-observation/recovery flow for when the robot's current cell does not meet the safety condition, and record the synchronised map, pose and clearance at the triggering moment; keep the 0.23 m traversal constraint. Also investigate this run's TF delay, then validate the new scene with repeated runs under fixed conditions. These are suggestions; this round did not modify the frontier algorithm, state machine or navigation thresholds.

## Reproduction and evidence

Run in an Ubuntu terminal (use a new output directory name each time):

```bash
source /opt/ros/jazzy/setup.bash
python3 "/workspace/IR_project/C_Exploration_Mission/06_experiments/run_blocked_headless.py" blocked_new_run
```

The runner automatically launches the background scene, verifies parameters, records ground truth, runs exploration, measures the stop velocity, stops this run's processes and evaluates. It refuses to overwrite an existing output directory.
'''
for i,p in enumerate(folders,1):
    name=p.name
    text += f'''
### Evidence from run {i}

- [Conditions and source hashes]({name}/inputs/protocol.json), [reference geometry]({name}/inputs/reference_geometry.json), [run parameters]({name}/tf_parameters.json).
- [Run data]({name}/exploration/run.json), [coverage and localization metrics]({name}/exploration/final_layout_evaluation.json), [supplementary diagnostics]({name}/diagnostics.json).
- [Scene log]({name}/scene.log), [exploration log]({name}/explorer.log), [ground-truth record]({name}/truth.jsonl), [stop velocity]({name}/stopped_velocity.json), [process and hash recheck]({name}/process_status.json).

![Run {i} coverage and trajectory]({name}/exploration/final_layout.png)
'''
(results/'blocked_headless_validation.md').write_text(text, encoding='utf-8')
print(results/'blocked_headless_validation.md')
