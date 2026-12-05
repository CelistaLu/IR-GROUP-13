# B's Offline SLAM Replay Check — 2026-12-01

Recommendation: use **S1 for the next round of full online integration testing**. This same-input offline comparison supports S1; the three-map acceptance has not been completed, and it has not been shown that false loop closures are eliminated in all situations. The formal configuration has not been changed yet.

## Inputs and environment

- Uploaded by the user: `handoff_B_results_20261201_162027.zip`, containing 6 full replays, one 120-second pre-check, the original maps and TF, parameters, logs and summary tables.
- Ubuntu 24.04.5, ROS Jazzy, ARM64 / QEMU / 6 vCPU, slam_toolbox `2.8.5-1noble.20261106.034518`.
- C's reference is the AMD64 build `2.8.5-1noble.20260915.204151`; all results on this machine explicitly record `build_differs` and use compatibility options. This is not passed off as an identical binary environment.
- All replays are at 1× speed; no 2× validation was run.

## Results

| Input | Parameters | Jumps | Scan nodes | Ceres solves / optimisation event clusters | Wall points ≤10 cm from ground truth | ≤25 cm | Occupied cells |
|---|---|---:|---:|---:|---:|---:|---:|
| Jump bag | S0 | 1 | 745 | 2 / 1 | 39.15% | 57.38% | 6833 |
| Jump bag | S1 | 0 | 745 | 1 / 1 | 91.17% | 100.00% | 3285 |
| Jump bag | S2 | 0 | 160 | 1 / 1 | 82.89% | 100.00% | 2425 |
| Normal control | S0 | 0 | 901 | 18 / 2 | 96.93% | 100.00% | 3194 |
| Normal control | S1 | 0 | 901 | 2 / 2 | 99.85% | 100.00% | 3307 |
| Normal control | S2 | 0 | 213 | 1 / 1 | 93.90% | 100.00% | 2999 |

The wall-point ratio is a one-directional geometric metric: "occupied-cell centres in this map that lie within the threshold of a ground-truth wall point". It is not map coverage, two-way map accuracy, sign detection accuracy or a course grade; drawing fewer walls can also raise some one-directional metrics. No separate map alignment was fitted here. Ground truth is used only for post-experiment evaluation. The provided result package does not include the reference grid itself, so this column comes from the replay output; this check independently verified the occupied-cell counts of the original maps.

## Why S1 first

1. On the jump bag, S0 reproduces the false loop closure at about 599 s into the mission: trigger displacement 1.115684 m, net displacement after settling 1.127929 m. This differs from C's online jump time by 0.002 s, both have 745 scan nodes, and the final map's occupied-cell count and map metrics are identical.
2. On the same input, neither S1 nor S2 triggered a jump, but S1's 10 cm ground-truth wall-point metric is 91.17% / 99.85% on the two inputs, better than S2's 82.89% / 93.90%.
3. S1 still has 1 / 2 optimisation event clusters on the two inputs, and runs with `do_loop_closing=true`. It did not reach zero jumps by turning off all loop closures. Event clusters are inferred from Ceres solve times following C's rule, and do not prove that every specific correct loop-closure constraint was kept.
4. S1 has the same number of scan nodes as S0 (745 / 901); S2 drops to 160 / 213. Every replay received all laser scans of the corresponding bag: 3027 / 3035, so S2's fewer nodes cannot be explained as frames dropped in transport; it changes the scan acceptance and matching conditions.
5. S0 on the normal control also passes the consistency check: 901 vs 901 nodes, zero jumps in both, and 2 event clusters in both; but there are 18 Ceres solves versus 16 online, and the final transform differs by about 1.95 cm / 0.128°, so it is not identical item by item.

## Raw record checks

- All 6 full replays have status=ok, and all 9 transport/TF checks are true; there is no clock going backwards, no forwarding of the original map-parent TF, and no extra map→odom publisher.
- The actual parameters after activation were checked: the 7 experimental parameters of S0/S1/S2 all match the handoff settings, and the parameter snapshots show no mismatch; all have restamp_tf=false, transform_timeout=0.2, do_loop_closing=true.
- final_map.npy was read independently, and all occupied-cell counts match the report; the TF CSV was read, its timestamps never go backwards, and its final values match the results; the last graph_history value matches the node count.
- Translation/rotation changes were computed independently from the TF CSV over a fixed 2-second window at 5 Hz; only S0 on the jump bag crosses the 0.5 m / 5° threshold; the full values are in replay_audit.json. This is an extra cross-check and does not replace C's frozen full detector with its settling judgement.
- The Ceres num_threads warning lines were recounted from slam.log and match the solve counts in each report. The solve count relies on this log proxy and is not independent ground truth for loop-closure constraints.
- The logs contain the already recorded warning about the uninitialised stack_size_to_use parameter, so passing this check must not be written up as "the logs have no warnings at all".

## Next steps

1. Send the original result package and this summary to C, recommending S1 as the parameters for the next integration round instead of blindly increasing the continuous chain length further.
2. Rerun the full online loop mission with the temporary S1 parameters: laser/SLAM, A's detection, B's camera time and coordinate transforms, C's exploration confirmation and deduplication, and finally the stop and logs. Check jumps/walls, duplicate registrations, position error, mission completion and TF/navigation.
3. Then run regressions on the branch and blocked scenes; once they pass, use one version-recorded parameter set for the formal baseline and proposed experiments.

This replay only reran SLAM. Although the bag names contain baseline/proposed, it is not a new comparison of the two exploration strategies, and it did not re-validate the online sign registration results of A/B/C. With only two fixed trajectories, the failure rate across all maps cannot be estimated. The magnitude of the final map→odom transform is SLAM's correction to the odometry frame and cannot be taken directly as the true localisation error.
