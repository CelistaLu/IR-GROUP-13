# TF stall investigation — 26 November 2026

## Scope and pinned inputs

This is a diagnostic investigation, not a SLAM fix or formal baseline/proposed result.
Production SLAM YAML, odometry, mapper, recorder and C mission logic are unchanged.

- B runtime: `f688e69248e4e1028f13c06395b59ae8b329467d`.
- C mission and original evidence: `9a4cea561d5b24878c4c3e68c6824eab79157db4`.
- Original C data: `05_validation/results/tf_comparison_20261126/` on that C commit.
- Cloud launcher: `scripts/run_tf_diagnostics.py`.
- Passive recorder: `scripts/tf_stall_probe.py`.
- Offline analysis: `scripts/analyze_tf_stalls.py ROOT`.

## Original evidence independently checked

C's diagnostic probe records every relevant raw TF callback, including repeated timestamps.
It uses best-effort QoS and records simulation time plus `time.monotonic()`.
Its raw default JSONL independently reproduces these receipt gaps:

| Start/end simulation time (s) | Monotonic receipt gap (s) | Odom TF messages received inside gap |
| --- | ---: | ---: |
| 48.000 → 50.403 | 2.402361 | 67 |
| 80.241 → 81.453 | 1.212085 | 34 |
| 116.751 → 120.192 | 3.442102 | 95 |

The default diagnostic launch log reports map/odom future-extrapolation errors at
requested simulation times 48.060 and 80.424, inside the first two gaps.
The raw restamp diagnostic has no corresponding multi-second gaps. It is one run,
not proof that restamp eliminates gaps. The six formal restamp navigation failures
do not have per-message traces, so their gap lengths cannot be reconstructed.

Across three formal runs per condition, C recorded 6/19 default and 6/17 restamp
TF-aborted navigation goals, excluding active cancellations. This small, unseeded
comparison does not establish a navigation benefit for either condition.

These are receiver observations: they do not by themselves distinguish publisher
blocking, transport loss, scheduling or observer problems. Healthy odom receipts
narrow the scope; they do not prove the whole simulator or host was unaffected.

## Source inspection

Reference implementation inspected: upstream slam_toolbox tag `2.8.5`, plus
upstream rclcpp Jazzy source. C's installed binary version still needs an exact
package-version record; source conclusions must be checked against that version.

- `tf_buffer_duration` constructs the history buffer. It is not a periodic 30 s job.
- The TF publication loop is a separate thread, normally every 0.02 s.
- With restamp disabled, stamp = latest scan header stamp + transform_timeout.
- With restamp enabled, stamp = node ROS time now + transform_timeout.
- `transform_timeout` is also used elsewhere, including scan TF filtering; this
  experiment changed two settings together and does not isolate their effects.
- The publication loop uses `rclcpp::Rate`, whose default clock is SYSTEM time,
  even though the transform stamp uses simulation time. Clock scheduling and
  simulation stamps are distinct questions.

Sources:
- https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp
- https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/rate.hpp
- https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/src/rclcpp/clock.cpp

## Additional lead: system-clock discontinuities

The default diagnostic launch log contains decreasing timestamp sequences from
the same process at both navigation failures:

- controller log lines 362–363: 1795669815.098081 → 1795669813.126915 (−1.971 s).
- controller log lines 405–406: 1795669844.998589 → 1795669843.979507 (−1.019 s).
- Later controller lines 409–414 jump forward about 27,235 s, while the raw TF
  diagnostic's monotonic/simulation duration remains about two minutes.

Logs can be reordered across stdout/stderr streams. These entries are a lead,
not proof of an actual clock adjustment at the stall. Do not change host time or
declare NTP/WSL the root cause from log ordering alone. The new recorder captures
wall time and monotonic time in each event to test this directly. A system-clock
jump could affect a SYSTEM-clock sleep independently of advancing ROS /clock.

The same periodic failures in the formal logs also have different elapsed times
in the two clocks. For example, default_02 has simulation intervals 32.184,
32.436 and 32.148 s, but corresponding controller log timestamp intervals
29.679252, 29.959078 and 29.677242 s. These comparisons motivate direct clock
measurement; without a synchronized monotonic trace for those runs they do not
separate system-clock corrections, real-time factor and logging effects.

## What the new recorder measures

- Every map→odom and odom→base_footprint receipt, stamp and transform. Per-message
  publisher GID is recorded only if the ROS binding exposes it; it is explicitly
  null on the tested Jazzy binding. Topic-level publisher endpoint GIDs are
  captured separately and cannot identify the source of each received TF edge.
- `/scan` and SLAM `/pose` receipts and original stamps; `/clock` receipts.
- Wall and monotonic time on the same observations; independent wall-driven heartbeat.
- SLAM process and per-thread CPU ticks, state and wait channel every ~0.2 s.
- Publisher endpoint identities and QoS every 10 s.
- Original-image-time map/camera and odom/camera lookup availability, sampled at
  2 Hz after about 0.2 s wall delay, with no latest-TF fallback.

The recorder is passive. It does not publish navigation goals, velocity, truth,
or perception, and does not change another node's parameters. It adds observable
load, so a cloud result is a reproduction attempt, not a matched formal run.
Image lookup success is availability only, not independent position accuracy.

For CPU analysis on another machine, check the recorded SLAM PID against the
PID in the launch log. Automatic discovery assumes one active SLAM process; if
several instances are running, the CPU attribution must not be accepted without
that check. A wait channel of `0` can indicate unavailable kernel information.

## Reuse on the original machine

In B's workspace, source the same ROS and workspace as C's existing run. This
example uses domain 207, as C's previous default diagnostic did; the new C run
must also use `--domain 207`. Use a fresh run ID and output directory.

```bash
export ROS_DOMAIN_ID=207
export ROS_LOCALHOST_ONLY=1
python3 scripts/tf_stall_probe.py --output results/unique_tf_diagnostic
```

Run the existing C command in another terminal with the same domain. Let it pass
several suspected periods, then Ctrl-C the probe after the normal mission cleanup.
The output directory must not already exist. Also preserve package versions:

```bash
dpkg-query -W ros-jazzy-slam-toolbox ros-jazzy-rclcpp ros-jazzy-nav2-controller
python3 scripts/analyze_tf_stalls.py results
```

The analyzer expects directories named `*_diagnostic/events.jsonl` inside ROOT;
`unique_tf_diagnostic` above follows that convention.

## Configuration decision

Keep the current default YAML as the diagnostic baseline, not as a claim of
superior accuracy. Do not select restamp/2.0 or an untested 0.5 timeout as the final
configuration just from pose-row validity. Freeze the common file and source
versions after navigation stability and original-image-time mapping are checked.
All startup invalid rows, mission failures and cleanup errors remain explicit.

## Cloud validation provenance

- Run 45879952360: B+C built. Default exploration had 6/6 successful navigation
  goals and restamp had 5/5, with no controller future-extrapolation errors.
  Both passive probes failed at the first TF callback because this Jazzy binding
  supplies a dictionary instead of an object. This run is not valid synchronized
  diagnostic evidence. Logs, mission outputs and the partial probes are retained.
- Run 45881622743: the added synthetic ROS API smoke test received all required
  streams but rejected a missing per-message publisher GID. Upstream Jazzy rclpy
  source confirms that this field is not exposed in the message-info dictionary.
  No long simulator runs started in this attempt. Unavailable identity is now
  explicit instead of being inferred from the topic endpoint list.
- Run 45882339418: actual ROS API smoke passed. Complete simulator diagnostic
  results are recorded below after analysis.

These synthetic API checks are not camera detection or navigation experiments.

## Valid complete diagnostic results

Run: https://github.com/CelistaLu/IR-GROUP-13/actions/runs/45882339418

Both probes exited 0, both harnesses exited 0, and actual node parameters matched
their requested configurations. The observed SLAM PIDs matched the launch logs
(25087 and 25712). Artifact SHA256:
`bea654c105d88b831ae60bf3ddb72ecde3488315fb5878d88b84faab3b9968d1`.

| Metric | Default | Restamp / 2.0 |
| --- | ---: | ---: |
| Mission simulation interval (s) | 2.805–140.400 | 5.400–171.201 |
| NavigateToPose goals succeeded / sent | 6/6 | 5/6 |
| Controller future-extrapolation messages | 1 | 0 |
| Maximum map→odom receipt gap in mission (wall ms) | 64.859 | 110.884 |
| Maximum map→odom receipt gap over whole launch (wall ms) | 86.683 | 198.228 |
| Valid sampled image-time map TF queries in mission, image stamp ≥ 5 s | 228/228 | 279/279 |
| Valid sampled image-time odom TF queries in same window | 228/228 | 279/279 |
| Mission pose rows with map_valid=false | 0/3823 | 0/4606 |
| SLAM CPU median / maximum sampled percentage of one core, whole launch | 5.18 / 39.18 | 5.05 / 31.11 |

No map→odom inter-receipt gaps over 0.2 s were observed. No system-versus-monotonic
clock steps exceeding 0.1 s were detected between recorded heartbeats. The average
simulation/wall ratios were approximately 0.837 and 0.880; these unseeded cloud
runs are not a controlled performance comparison with each other or C's host.

The default TF message is a distinct, smaller symptom: at simulation time 91.620,
controller wanted a map/odom transform while its latest stamp was 91.601 (19 ms
short). Raw map→odom messages continued arriving with stamp 91.601 until the next
scan-based update. FollowPath aborted and retried internally, and the overall
NavigateToPose goal succeeded. Therefore 6/6 final goal success does NOT mean
there were zero lower-level TF errors, and a raw-message-gap check alone would
miss this case.

The failed restamp goal aborted at simulation time 9.039 with action status 6
and result error=0. The launch log shows a ComputePathToPose acknowledgement
timeout and FollowPath halt/cancel errors. It is not a TF102 failure. Later
controller progress-check failures recovered internally. All are retained.

Both mission stops were verified, all actions terminal, and both recorder
metadata files closed. SIGINT-related node exit -2 messages remain in the cleanup
logs; this is not a claim that every process returned exit code 0.

Long intervals between SLAM `/pose` messages alone are not evidence of a stall:
SLAM can skip scans that do not meet motion thresholds. Raw scan receipts,
transform values, stamps, thread information and robot motion must be considered
together.

## Current conclusion and required handoff

The cloud run did not reproduce C's 1–3 s map→odom receipt gaps. It did reproduce
one short default timestamp-availability error without any raw TF receipt gap.
This does not validate a final SLAM configuration or identify the original cause.
Image checks establish sampled TF availability only: A's detector, independent
sign-position error, loop/blocked maps and a full sign-finding task were outside
this diagnostic run.

Next, capture one default run on C's original machine using the new probe, with
the same ROS domain as the mission. Confirm the installed SLAM/rclcpp versions
and selected SLAM PID. Preserve the synchronized scan, raw TF, CPU and two-clock
recording before deciding whether the next change belongs in the host clock,
publication scheduling, SLAM processing or configuration. Do not promote an
untested timeout or restamp setting to the shared 36-run configuration yet.

Machine-readable evidence is in `docs/tf_evidence/` next to this document. Full
cloud raw records are in the Actions artifact linked above (30-day retention).
