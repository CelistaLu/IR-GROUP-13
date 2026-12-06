# Three-map integration and handoff — 16 November 2026

## Scope and evidence

This update adapts B to A commit `9ca4ac3482d88f1f495f071b6e038f19c37c24ac`,
based on B `92d9b05acce593fdc15b9d9184505b5247b2b4a4`.
A's simulation subtree is included unchanged. Scenario adaptation is implemented;
ROS/Gazebo validation and real detector integration are the next steps.

| Scene | Spawn x/y (m) | Inventory | Intended check |
|---|---|---|---|
| branch | -2 / 0 | 3: one per class | First integration and manual navigation |
| loop | -4.5 / 0 | 6: two per class | Loop layout, repeated-class identity, obstacle handling |
| blocked | -4.5 / 0 | Same 6 as loop | Detours, inaccessible areas and incomplete-mission termination |

The blocked world's north VALVE target remains in the inventory. Physical inability
to approach it is not proof that it cannot be seen. Visibility and usable pose
estimation must be tested. Keep it in the inventory and record partial completion if the mission cannot find
all targets. Each world is a separate run, not a combined map.

## Build and run in Ubuntu 24.04 / ROS 2 Jazzy

These commands reproduce the original integration workflow from the submission repository root.

```bash
cd 06_experiments/mission_integration_20261124/members/yuxuan_lu/localization
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --base-paths src
source install/setup.bash
bash scripts/test_offline.sh
ROS_DOMAIN_ID=113 python3 scripts/ros_smoke.py
```

Domain 113 must be unused. The ROS tests publish synthetic data and must not share
a running experiment's domain. They are not mission results.

Run one scene at a time, stopping all nodes of the previous run first:

```bash
bash scripts/start_with_a.sh scenario:=branch navigation:=true record:=true run_id:=branch_pilot_001
```

```bash
bash scripts/start_with_a.sh scenario:=loop navigation:=true record:=true run_id:=loop_pilot_001
```

```bash
bash scripts/start_with_a.sh scenario:=blocked navigation:=true record:=true run_id:=blocked_pilot_001
```

Use a fresh run ID every time. Do not launch A's simulator alongside this launcher.
`rviz:=false` is available for headless tests. A/C may agree a shared SLAM YAML via
`slam_params_file:=/absolute/path/to/shared_slam.yaml`; use the same parameters for
baseline/proposed comparisons. The selected file's hash is recorded.

In a second terminal, from the localisation directory:

```bash
bash scripts/runtime_check.sh
```

In RViz, use the Displays panel's **Add → MarkerArray**, then select
`/inspection/observation_markers`, with Fixed Frame `map`. These orange temporary
previews appear only after valid detections reach B. An empty display with no
real detector is expected. C's eventual confirmed record layer is separate.

## What changed

- Select the matching world, spawn and strict target-ID/class inventory.
- Keep target ground-truth coordinates out of runtime scenario configuration.
- Retry pose TF at each odometry sample's original time for up to 0.4 simulation
  seconds; record explicit timeout, overflow or shutdown reasons.
- Record mapped observations, including invalid inputs, in CSV with image times.
- Flush logs and atomically close metadata on orderly recorder exit. Record selected
  scene and expanded world/robot/parameter hashes. Metadata closure is not success.
- Display temporary unconfirmed map observations. Do not count them as inspections.
- Avoid nounset failures while sourcing ROS shell setup files.

The SignDetection and MappedObservation message definitions are unchanged.

## Next runtime acceptance steps for B and D

1. Rebuild and run isolated ROS smoke tests. Preserve the output and tested commit.
2. Launch loop and blocked independently. Confirm one odometry publisher, active
   SLAM, scans/images, camera TF, and a short reachable manual goal. Check stopping.
3. Stop with Ctrl-C and inspect `results/<run_id>/metadata.json`: it should be
   `closed`, with scenario/context/counts. Compare valid pose TF fraction before and
   after the retry change; report observed values, not assumed improvements.
4. Connect one real A detection. Check the original camera stamp/frame, metric
   pose, mapped observation, orange preview and CSV row. Repeat while moving.
5. Check known invalid/missing-TF inputs remain invalid. Synthetic tests must use
   separate run IDs and never enter experimental statistics.
6. With C, connect confirmation and autonomous goals, then verify deduplication,
   time budget, no-progress/failure termination, measured stopping and final records.
7. Repeat across all scenes, then freeze thresholds for paired experiments. Record
   actual success, targets found, time, distance and independently aligned error.

No ROS, Gazebo, real detection or navigation execution was available in the code
editing environment. The 56 offline tests validate mathematics, configuration,
asset inventories, bounded retries and file lifecycle only. Added ROS tests remain
pending in the VM. See `test_results_20261116.txt`.

## Monday handoff decisions

| Owner | Next action / decision |
|---|---|
| A + B | Test A's detector using B's bridged camera and actual CameraInfo. Agree original image timestamp, optical frame, metric camera pose, corner ordering, image evidence and measured reprojection RMS. A 2D box alone is insufficient. |
| A + B + C | Resolve identity for two instances of each class in loop/blocked. Current message IDs are strings. World model names are an evaluation inventory, not camera-derived identity. Do not assign IDs by reading true world positions. If anonymous detections are required, agree a versioned interface before changing it. |
| A + B | Verify board geometry: templates use 0.48 m width, 0.32 m height and 0.02 m thickness. Agree whether pose origin is board centre or graphic plane (offset 0.011 m), and verify camera extrinsics in the integrated model. |
| A + C + D | Confirm blocked target visibility and the intended failure/time-budget case; retain all six targets and record the achieved count and termination reason. |
| B | Run the new ROS tests and all three scenes; validate real camera-to-map observations; provide preview markers and telemetry. Persistent confirmed markers await C's final-record contract. |
| C + B | Align string IDs, simulation clock and shared SLAM configuration. Agree confirmed-record topic/message and time semantics; C owns association, deduplication, counts, autonomous goals and termination. |
| D + all | Run repeatable system checks using this README, save revision/config hashes and failure evidence, then coordinate paired experiments. Each owner fixes their own module. |

For submission, keep reproducible code/configuration and actual results together.
Use the four-page report for quantitative comparison, interpretation and limitations.
Keep personal contribution reports separate. The
report submission deadline remains unconfirmed in the supplied teacher email;
the viva date is not the report deadline.

## Automated loop / blocked checks

The GitHub workflow `B loop and blocked map checks` builds on Ubuntu 24.04/Jazzy,
runs synthetic ROS interface tests, then starts both scenarios sequentially without
RViz. The bounded check uses a short navigation goal selected from observed free
space, checks fresh odometry below 0.02 m/s and 0.05 rad/s for two simulation seconds,
and preserves logs, camera frames, map snapshots and recorder metadata as artifacts.
It does not test full exploration, all sign detections or the blocked detour.

The same batch can run in the VM after building, with no manual RViz interaction:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_map_batch.py
```

Run this in the graphical Ubuntu session, with no existing experiment on domains
161 or 162. Each scene gets a separate ROS domain and Gazebo partition. Fresh results
are saved under `results/batch_<timestamp>_<pid>/`. Failure reports remain failures;
review `summary.json` and logs before drawing conclusions. The GitHub job has a
35-minute cap, including dependency installation. Workflow availability and execution
must be confirmed from the actual Actions run; adding scripts is not test evidence.

### First cloud attempt

Run: https://github.com/CelistaLu/IR-GROUP-13/actions/runs/43799312680

The Ubuntu runner started, but checkout returned `Repository not found` on all
three attempts using its supplied repository token. ROS setup, build and simulation
did not run. No map or camera artifacts were produced. This is a repository-access
failure, not a simulation result; the specific access cause has not been established.
The local batch command above remains available in the existing ROS VM.
