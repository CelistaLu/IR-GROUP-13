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

Cloud results are added below after the run completes.
