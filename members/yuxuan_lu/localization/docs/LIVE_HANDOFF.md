# Live A-to-B single-board validation

A is pinned to `6306b80a61f9e86d7f803a6d7b9be2dfcb774863`.
B runtime is based on `f688e69248e4e1028f13c06395b59ae8b329467d`.
The added scripts and workflow do not alter the production detector or mapper.

## Scope

This test receives actual Gazebo camera images, runs A's live node and PnP,
then verifies B's map observations against TF at the original image timestamp.
It also checks that A's saved PNG matches the subscribed image, and that B's
recorder closes its metadata.

The fixture copies B's branch world into a temporary directory, removes the
other two sign models and places one EXIT board at the explicit pose stored
in `run_context.json`. `target_id=sign_exit` is a manually configured test ID.
No truth pose is passed to the detector or mapper. Fixture placement is not
an online identity method or an original-map performance result.

The test covers a stationary single-board handoff. C confirmation, repeated
same-class boards, navigation, original-map missions, detection accuracy and
map-position accuracy against independent truth are outside this test.

## Run

Build and source B's workspace as described in README.md. A's pinned checkout
must contain `members/sheng_lin/simulation/vision`, including artwork assets.
Install OpenCV, `cv_bridge`, `message_filters` and `rosbag2_py` in the same
ROS Jazzy Python environment. The last dependency is currently imported by
A's reused offline PnP module even when the live node is used.

From `members/yuxuan_lu/localization`, with ROS Jazzy and B's install sourced:

```bash
xvfb-run -a -s '-screen 0 1280x720x24' python3 scripts/run_live_handoff.py \
  --a-simulation /absolute/path/to/A_checkout/members/sheng_lin/simulation \
  --output "$PWD/results/live_single_board_NEW_RUN"
```

Use a fresh output directory. This launches its own Gazebo/SLAM/mapper/recorder
stack in ROS domain 173 and a unique Gazebo partition; do not run another stack
in that ROS domain. Navigation is disabled. The detector publishes on B's
existing `/inspection/detections`; it is configured with `use_sim_time=true`,
`target_id=sign_exit`, `expected_class=EXIT` and an absolute evidence directory.
The exact commands, versions and modified fixture are preserved in the result.

Read `summary.json`, `probe.json`, detector/launch logs, `detections.jsonl`,
`mapped.jsonl`, source images and recorder CSVs. A successful readiness probe
requires at least three distinct validated observations and ten camera samples,
with all sampled camera TF/calibration checks passing after warmup. Those
sample minimums are screening choices, not course grading thresholds.

## First observed result, 22 November 2026

Run: https://github.com/CelistaLu/IR-GROUP-13/actions/runs/45034522750

- Build and the existing 56 offline tests passed.
- Received 123 images and 21 actual image-derived detections.
- B produced 20 valid map observations; one earliest observation was explicitly
  rejected because image-time TF was unavailable during startup.
- All 100 post-warmup camera samples had matching calibration and exact-time TF.
- The 20 validated observations preserved fields and had matching saved images.
  Recomputed map-pose composition agreed in this stationary run; this is an
  interface consistency check, not an independently measured accuracy result.
- Recorder metadata ended `closed`, with 20 valid and one invalid observation.

Startup rejection remains in the evidence. Consumers must not count invalid
observations, and C should wait for readiness before starting a mission.
A's current node processes exactly one accepted detection of a configured class,
with a manually configured ID and at most one publish per wall second. A saved
`image_ref` is a basename, so the evidence directory must accompany the run.

D's separate blocked-map record is at
`feature/rzp-validation:members/rzp/testing/2026-11-14/04_BLOCKED_MAP_RUN_20261122.md`.
It reports successful short navigation but metadata remaining `recording`.
This test's clean close does not resolve D's original run; retain that record and
check the launch shutdown log and actual source result directory with D.

## Latest branch verification

Run: https://github.com/CelistaLu/IR-GROUP-13/actions/runs/45034644695

Head `c4a5660e507c848c0b744311e2fbe00c4a22ba8d` was tested via PR merge checkout
`088699f5c4ae50fc615806831f0da0a0139db995`. It includes explicit preservation
of the xacro namespace in the generated temporary fixture.
Build/module checks and live handoff passed. The probe received 119 images,
21 detections and 21 mapped messages: 20 validated map observations plus one
startup TF rejection. All 99 post-warmup camera checks passed; recorder closed.
Raw artifacts are retained on the Actions run. The two runs are repeatability
checks of the same stationary fixture, not independent robustness trials.
