# C mission ROS adapter

`g13_mission` connects the original `MissionMachine`, `FrontierSelector`, and
`TargetRegister` to ROS 2 Jazzy. `MissionMachine` and `strategies.py` are unchanged.
The algorithms are installed directly from their original source directories by
setuptools `package_dir`, as `g13_mission_logic`, `g13_frontiers`, and
`g13_target_register`. There is no duplicated algorithm implementation and no
runtime `sys.path` modification. Frontier imports gained package-relative imports
with a fallback for the existing standalone tests. Use a normal colcon build
(not `--symlink-install`) for these external source-directory mappings.

## Build and launch

From the submission repository root, build C in B's colcon workspace and start the Branch simulation.

```bash
bash tools/build.sh
source /opt/ros/jazzy/setup.bash
cd 06_experiments/mission_integration_20261124/members/yuxuan_lu/localization
source install/setup.bash
bash scripts/start_with_a.sh scenario:=branch navigation:=true record:=true run_id:=NEW_B_RUN
```

In a second terminal at the submission repository root, use the same ROS domain and load the workspace.

```bash
source /opt/ros/jazzy/setup.bash
source 06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash
ros2 launch g13_mission mission.launch.py scene:=branch run_id:=NEW_C_RUN output_root:="$PWD/results"
```

Do not run A's all-in-one launcher at the same time. Start only A's vision node
when required. `03_src/ros/g13_mission/scripts/live.sh` is a reproducible isolated test harness using B's
launcher. It executes B's committed CRLF launcher with LF-normalized text and its
original `$0`; the source file is never edited. All run IDs must be new.

The scenario inventory comes from B's installed
`g13_localization/config/scenarios.yaml`. Optional `required_target_ids` is an
explicit subset of that inventory, used only for the single-EXIT MVP. For example:

```bash
ros2 run g13_mission mission_node --ros-args --params-file 03_src/ros/g13_mission/config/mission.yaml \
  -p run_id:=single_exit_NEW -p 'required_target_ids:=[sign_exit]'
```

The SLAM file defaults to B's installed `config/slam.yaml`. If overriding, pass the
same file to both B's `slam_params_file` launch argument and C's
`slam_params_file` parameter. C records the file and hash; the test harness also
queries the live SLAM and behavior-server parameters. Merely changing C's
parameter does not reconfigure B. B uses `transform_timeout: 0.2` without explicit
`restamp_tf`; the historical C configuration uses `restamp_tf: true` and
`transform_timeout: 2.0`. These are different experiment conditions.

From B `60116ee` (PR #8), B's `slam.yaml` itself carries the five S1 loop-closure
values, so S1 runs need no `--slam-params-file`. The same B revision maps
empty-ID detections of scene classes by default; the continuous-detector entry
therefore passes no class-only launch switch and needs no local B patch.

## Identity and completion

* `trust_id` is the default. ID/class pairs must match the selected inventory.
  IDs are exported unchanged. An invalid B observation may trigger a candidate
  but its pose is never read and it never contributes evidence.
* `class_position` ignores the message's ID for association. Same-class positions
  within `association_radius_m` (default 0.5 m) associate to one C instance. IDs
  such as `C_VALVE_1` are exported unchanged. Required counts come from the
  scene's class counts. There is no runtime mapping to inventory IDs and no use
  of target truth positions.
* Scoring: `summary.json` and `run_context.json` record `b_evaluator_matching`.
  `trust_id` CSVs work with B's fixed-ID scorer. `class_position` CSVs need B's
  offline one-to-one class/position matcher, the default from B revision
  `7ca8486` (`feature/b-runtime-id-evaluation`). Since 2 December 2026 C's
  integration workspace pins that branch at `60116ee` (PR #8 merged), so the
  installed scorer has it; the earlier pin `f688e69` did not. The group still has
  to confirm this policy and freeze its tolerance.

### When a sign becomes an instance (`class_position`)

Changed 26 November 2026, at the user's decision: **an instance is created only
after an accepted registration**, anchored at the confirmed mean position.

* Before that, a sighting only *holds* a slot. A hold lasts while the unchanged
  core still refers to the slot (cancel wait, confirmation, cooldown, pending
  registration; read by `core_slot_busy`) or for `association_hold_s` (default
  2 s, longer than A's 1 s publication interval) after the latest sighting.
* An unconfirmed anchor follows the latest sighting of its sign. A confirmed
  anchor is fixed, so revisits of a registered sign never use a new slot.
* Released holds free their slot. A noisy or spurious first sighting therefore
  costs at most one failed confirmation attempt, never a class slot.
* While a slot cools down after a failed attempt, it stays held at that sign, so
  the cooldown still applies to the same physical sign. If every slot of the
  class is registered or held, a new sighting waits (`class_quota_reached`).
* A sighting within radius of two instances, or of two holds, is rejected as
  ambiguous.

Remaining risk: if a *confirmed* position is itself more than the radius away
from later views of the same sign (a biased far estimate), that sign can be
registered twice. On the loop/blocked maps same-class signs are 3.5–6.0 m apart,
so the radius can be checked against measured confirmation errors before it is
frozen. Cooldown counts are per slot, so after a hold is released a slot's
failure history can apply to a different sign. These are adapter implementation
choices, not a validated identity algorithm; live repeated-class runs are still
required.

## Execution and stop guarantees

One `SingleThreadedExecutor` timer owns the only `dispatch_many` call. Received
events are queued, assigned the current simulation dispatch time (their receipt
time is retained), then processed with the core's simultaneous-event priorities.
Actions execute only after the dispatch returns. The machine is created only
after inputs are healthy, all three Nav2 action servers are ready, and the
navigator/planner/controller/behavior lifecycle states are ACTIVE. Startup consumes no
mission budget. The 5 Hz timer, deadlines, health ages and stop dwell use simulation
time. No `/cmd_vel` publisher exists.

Action acceptance/result/cancellation use futures. A late accepted goal is still
cancelled. A cancel-service reply alone never produces `CANCEL_ACK`: all submitted
motion goals must have terminal results, followed by/alongside measured fresh
odometry below 0.02 m/s and 0.05 rad/s for 1 s after the stop request. Gaps over
0.25 s reset the dwell; missing/old/duplicate odometry cannot prove a stop. The
cancel deadline is exclusive. A result/acceptance communication error is not
treated as proof of termination. STOP is idempotent and a resumed sweep waits
behind its measured stop barrier.

Frontier CPU work uses one serial worker; disk writes use another ordered worker.
Neither worker accesses ROS or dispatches the core. Selection tries at most three
ranked candidates, asynchronously plans each, applies the shared cleanup cost
gate, and defers rejections. It returns before the core selection deadline.
Navigation completion waits asynchronously for a newer map (up to 6 s) before
`selector.finish`; selection waits for that observation step. Successful arrival
may start Spin while this fresh-map wait runs. No scan success is fabricated.
The current goal's gain is computed at most once for a map/goal pair.

Confirmation starts after verified cancellation and accepts only distinct image
stamps acquired during that attempt. All accepted positions must have maximum
pairwise 3-D separation strictly below 0.3 m. Their mean is registered, the latest
evidence reference represents the CSV row, and all references/stamps remain in the
evidence log. Confirmation time, not acquisition time, is the CSV stamp.

The state machine supports only the implemented Baseline strategy here; other
strategy names fail explicitly. Live Proposed and the optional shadow mode are
not implemented. Required inputs are scan, wheel odometry, map-to-base TF, camera
images and map. Detection silence is not camera failure. Wheel ERROR triggers
stopping; B's latched wheel faults require restarting the run, not a pose reset.
Health notifications are edge-triggered. Repeated high-priority stale events must
not suppress the core's cancellation acknowledgements and recovery timeout ticks.

## Outputs and validation scope

`results/<run_id>/` contains the requested JSONL logs, `targets.csv`, `summary.json`,
`final_map.npy`, `final_map.pgm`, map YAML/metadata, plus parameter provenance,
telemetry and adapter diagnostics. Each failed attempt is retained. A completed
core without a verified final stop is reported as `completed: false` with
`final_stop_unverified`; the original core outcome is retained separately.
Known grid area is not true coverage. Coverage evaluation reads scene geometry
only after the run and is never fed back to the mission.
The launcher's random seed is not controlled: `seed` is null and
`seed_controlled` is false. The C `seed` parameter is retained separately as
`requested_seed_metadata`; setting it does not seed Gazebo.

`/mission/state` publishes JSON on state/phase changes. Confirmed green text
markers on `/mission/confirmed_markers` are separate from B's orange previews.

`tests/test_support.py` and the register tests run without ROS. The action adapter
mock tests need installed ROS types but no graph/simulator. They are not live
evidence. Actual live results, including failed attempts and historical comparison,
are recorded in the [November integration report](https://github.com/CelistaLu/IR-GROUP-13/blob/544bde43e7de17c91578f7979e6f6221ad6e749e/05_validation/results/mission_node_20261124/validation.md).
Final verification: 152 tests passed, followed by successful branch exploration,
single-EXIT confirmation and camera-delivery dropout protocols. The branch run
still had three Nav2 TF-error results under B's default SLAM configuration; the
report preserves these and all earlier failed runs.

Sweep outcomes (changed 26 November 2026): a Spin that is refused or aborted
without a cancel request (for example error 703, collision ahead) is sent to the
core as `SWEEP_FAILED` with its status and error, and the core selects another
goal at once. A sweep timeout cancels the rotation behind the stop barrier and
then selects another goal. Neither uses a recovery attempt or repeats the sweep at
that viewpoint; `summary.json` counts them as `sweeps_failed`. This replaces the
earlier behaviour, which waited for the core timeout, entered recovery and retried
the same blocked sweep (run `tf_restamp_02` ended by `recovery_limit` this way).
Selection timeouts still consume recovery attempts.
A accepts one configured-class sign per frame, uses a manually configured ID and
publishes at most once per real second. No truth-based identity or runtime target
positions are introduced to work around these limits.
Signal-triggered shutdown also waits on the simulation-time timer. If `/clock`
is paused or absent, resume it to let cancellation/stop verification finish;
the test harness has an outer wall-time guard and never treats forced shutdown
as proof of stopping.

Run the following commands from the submission root in WSL, using fresh IDs.

```bash
bash 03_src/ros/g13_mission/scripts/live.sh --test exploration --run-id branch_NEW --domain 188
bash 03_src/ros/g13_mission/scripts/live.sh --test mvp --run-id exit_NEW --domain 189
bash 03_src/ros/g13_mission/scripts/live.sh --test fault --run-id fault_NEW --domain 190
```

The MVP recreates B's documented handoff fixture before starting the simulator;
only fixture setup reads/writes its sign placements. A receives real images,
calibration and the manually configured `sign_exit` ID. Saved `image_ref` values
are A's basenames: retain the accompanying validation run's `images/` directory.
The fault harness relays actual camera messages and withholds delivery to C for
six simulation seconds. It ends the run through SIGINT after recovery; the core
records this requested shutdown as `unrecoverable_fault`, not mission completion.
