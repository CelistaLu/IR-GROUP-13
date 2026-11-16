# Third map readiness evidence: 2026-11-16

Baseline simulation commit: `9ca4ac3`. One continuing live-SLAM session.
Manual operator-selected map goals. No teleportation or world geometry modification.
These are scene/camera readiness probes, not autonomous mission or detector trials.

## Navigation and image evidence

| Probe | Goal map (x,y,yaw) | Nav status/error | Wall s | Recoveries | Stop max v / w |
|---|---|---|---|---|---|
| north_front | [4.5, 2.9, 1.570796] | 4 / 0 | 6.64 | 0 | [0.0, 0.0] |
| valve_control | [4.1, 2.7, -1.570796] | 4 / 0 | 4.05 | 0 | [0.0, 0.0] |
| exit00 | [0.0, 0.0, 3.141593] | 4 / 0 | 22.24 | 0 | [0.0, 0.0] |
| exit01 | [0.5, -2.2, -1.570796] | 4 / 0 | 9.08 | 0 | [0.0, 0.0] |
| upper_stage | [4.5, 2.8, 0.0] | 4 / 0 | 29.8 | 0 | [0.0, 0.0] |
| east_stage | [6.5, 3.1, 0.0] | 4 / 0 | 4.73 | 0 | [0.0, 0.0] |
| electric05 | [9.0, 0.0, 0.0] | 4 / 0 | 11.7 | 0 | [0.0, 0.0] |
| electric04 | [7.0, -3.6, -1.570796] | 4 / 0 | 15.13 | 0 | [0.0, 0.0] |
| electric04_centered | [7.0, -3.6, -1.05] | 4 / 0 | 1.74 | 0 | [0.0, 0.0] |

Action status 4 and error 0 indicate Nav2 success. Times above use a wall clock.
The probe records fresh callback speeds over its final 1.5 WALL seconds; this is
distinct from the timestamp-based 1 SIM-second stop check in camera_fixed.json.
The 90 wall-second / 3 recovery cancellation guard belongs to the manual probe,
not to the production mission controller or Nav2 configuration.
nav_probe.py archives the original probe; nav_probe_with_trace.py archives the
later version with planned path and sampled latest-map-TF route diagnostics.
These diagnostic scripts accept x y yaw label and write under /tmp/map3_acceptance.
Do not run archived map goals blindly after a restart or use them online.

## Image review

image_review.json maps offline instance labels to reviewed raw images. All five
accessible boards have a complete graphic and readable class text. The first
electric04 image is retained as a rejected clipped view; the centered retry passes.
north_front shows the opaque northern blocker and no northern VALVE.
Earlier north_front and valve_control images predate the optical-frame repair;
their old frame headers are retained honestly and must not be used as valid pose messages.
camera_fixed repeats the visible VALVE view after the repair.

## Geometry and sensor checks

geometry.json contains source hashes, exact world bounds and six truth labels.
It verifies original world preservation, lower barrier overlap and north enclosure.
This file and all coordinate-bearing probe records are evaluator-only truth.
camera_fixed.json verifies 47 RGB and 47 CameraInfo messages in 10 wall seconds,
exact acquisition pairing, one publisher each, valid K, optical-frame TF at image
time and zero speed during a fresh 1 sim-second acquisition window.
Measured rates were about 4.60 wall Hz / 4.89 sim Hz. This is one VM sample,
not a guaranteed frequency or a detector throughput result.

## Acceptance boundary

Scene geometry and five positive visual examples are established. The real
detector, relative-pose accuracy, unique-target association, autonomous stopping
and repeated paired mission trials remain untested. No 6/6 success is claimed.
The impossible northern observation stays in the six-target inventory.
See ../../../BLOCKED_SCENARIO.md for criteria, next gates and reproduction.

## Fresh cross-region detour

lower_detour.json/png records right-lower to left-lower navigation. Result: 47.55 wall s, 0 recoveries, Nav2 status 4 / error 0.
The sampled latest-map-TF trajectory reaches y=3.028 m, confirming the upper route rather than a lower barrier crossing.
The trace includes sim stamps and TF stamps; it is a SLAM estimate, not ground-truth odometry or an exact image-time transform.
This route also traverses the remaining northwest passage; it is a manual connectivity probe rather than an autonomous exploration trial.

## Lifecycle checks

duplicate_bridge.json verifies rejection of a second camera publisher helper.
camera_cleanup.json retains an inconclusive first attempt (graph discovery had not completed).
camera_cleanup_verified.json verifies live images before SIGINT, removal of both owned bridge processes, and continued scan publishing.
camera_restarted.json/png records a passing restarted stream and acquisition-time TF/stop check.
The strengthened stop checker requires odometry timestamps spanning at least 0.9 s inside the preceding 1.0 sim-second window; this run spans 0.972 s.
