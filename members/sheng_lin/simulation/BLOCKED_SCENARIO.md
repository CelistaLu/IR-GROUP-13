# Underground blocked scenario acceptance

Updated 2026-11-16. ROS 2 Jazzy / Ubuntu 24.04 UTM.
Baseline: A simulation commit `9ca4ac3`. This document defines acceptance
separately from the evidence already collected.

## Scenario contract

The third scene is a negative control for an inaccessible, occluded target.
Keep all six sign instances: EXIT x2, VALVE x2, ELECTRIC x2.
`config/blocked_mission_contract.json` contains the public counts and stop
thresholds, without target coordinates. Do not change the denominator to five.
The northern `loop_sign_valve_02` cannot be observed from accessible ground
space with the present fixed camera. The other five need positive image evidence.
A correct incomplete result can pass the negative-control test; it is not a
six-target mission success. A false six-target success fails acceptance.

## Reproduction

From this simulation directory, in separate terminals:

```bash
bash scripts/start_blocked.sh
bash scripts/start_blocked_camera.sh
```

Keep the camera helper running. Stop an older manual camera bridge first;
the helper refuses to start over an existing camera publisher. It owns only
its camera bridge subprocess and stops it on Ctrl+C. Start it again after
restarting the simulator. Existing software-rendering settings stay in
`start_blocked.sh`; no robot SDF, original world, or rendering change is needed.

After parking the robot, with the ROS environment sourced:

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/check_blocked_geometry.py --out /tmp/blocked_geometry.json
python3 scripts/check_blocked_camera.py --out /tmp/blocked_camera
```

The geometry checker is OFFLINE evaluation only. It reads world truth and must
not be imported by an online explorer, detector, or mission controller.
The saved map `maps/underground_blocked_v1.yaml` is an offline artifact; live
SLAM trials must not load it as prior occupancy knowledge. World positions
must not be treated directly as SLAM map positions.

## Gate A: scene and sensor readiness

| Check | Pass condition | Evidence / method |
|---|---|---|
| Preservation | Original loop scene unchanged except three added collision obstacles | Canonical XML comparison after removing only blocked_ring, blocked_north_branch, partial_rubble |
| Target inventory | Six unique IDs; class in EXIT/VALVE/ELECTRIC; JSON pose agrees with SDF | Offline geometry checker |
| Lower blockage | Ground robot cannot cross the lower barrier; an upper route remains usable | Collision geometry plus bounded Nav2 route trace; no teleportation |
| Partial rubble | Reach points on both sides through the remaining corridor | Nav2 result and trajectory / image evidence |
| Northern closure | Barrier continuously overlaps both sides; back cap closes chamber | Offline enclosure certificate; unknown-space planner rejection alone does not count |
| Positive visibility | Five accessible instances have a complete, readable RGB view from reached, stopped poses | Raw PNG plus acquisition metadata and human review |
| Negative visibility | North VALVE remains hidden behind opaque geometry | Height/enclosure certificate plus front-facing blocker image |
| Camera stream | Advancing 320x240 RGB8 images; matching CameraInfo stamps, valid K; one publisher per topic | Bounded camera checker; record measured sim and wall rates |
| Camera frame | Image and CameraInfo use inspection_camera_optical_frame; map TF exists at acquisition stamp | Bounded camera checker |
| Stop to observe | Fresh odometry has v <= 0.01 m/s and abs(w) <= 0.02 rad/s for 1 sim second | Acquisition-time check; navigation success alone is insufficient |

The camera helper derives actual extrinsics from the SDF link AND sensor poses.
For this baseline, base_link to optical translation is (0.133,-0.094,0.214) m;
quaternion xyzw is (-0.5,0.5,-0.5,0.5), with equivalent negated quaternion valid.
The pre-existing URDF camera_link transform has a different origin and must
not be substituted for the sensor frame. Optical axes are x right, y down, z forward.

Northern chamber interior is approximately x=(-1.12,1.12), y=(4.30,5.12)
in WORLD coordinates. Camera height is 0.224 m in the measured upright pose.
The offline proof allows base_link z <= 0.02 m, hence sensor height <= 0.234 m.
The sign top is 0.50 m; minimum enclosing obstacle height is 0.90 m. Every ray
from accessible exterior ground space to this sign crosses an opaque boundary
below its top. The certificate assumes static geometry and an upright fixed
ground camera; changing camera height, geometry, or robot motion model requires revalidation.

## Gate B: real visual detection and relative pose (next development stage)

1. Consume only RGB, CameraInfo and calibration/physical sign dimensions.
   Do not obtain detections or instance locations from the world JSON, Gazebo
   model states, a stored semantic map, or hard-coded target waypoints.
2. Classify EXIT / VALVE / ELECTRIC from actual pixels and estimate the SIGN
   CENTRE relative to the optical frame in metres. A colour rectangle alone
   does not establish semantic class or a valid six-DoF pose.
3. Use the existing B-owned `g13_interfaces/SignDetection` contract: image
   acquisition header, target_id (only if actually supported), class_label,
   camera_pose, reprojection_error_px, valid and image_ref. Do not introduce
   a competing message definition. Identical visual instances cannot acquire
   unique IDs from world coordinates. B/C must associate repeated observations.
4. Preserve acquisition time through B's mapping transform. Missing calibration,
   missing TF, stale images, invalid geometry or excessive reprojection error
   must produce an explicit invalid result rather than a fabricated map pose.
   Log an invalid reason even where the shared message has no reason field.
5. Initial development gates: at each of the five positive views, >=90% correct
   valid classifications over 30 stopped frames; zero accepted detections on
   30 wall/blocker frames; reprojection RMS <=2 px and position error <=0.10 m
   and orientation error <=10 degrees against separately recorded offline truth. These are acceptance thresholds,
   not measured performance. Freeze sample sets and thresholds before evaluation.
6. Keep evaluation images separate from any images used to tune the detector.
   Include different distance, angle, lighting/contrast, partial occlusion and
   no-target views; report per-class results and every rejection reason.

No real detector or detector performance is claimed by the camera check or
manual navigation probes. ArUco adoption has not been assumed or implemented.

## Gate C: autonomous integration and repeatable trials

- C owns exploration, navigation and stop-to-observe motion. Run without manual
  goal selection, prior occupancy/target positions, teleportation or online truth.
- Keep unique expected counts at 2 per class. Repeated sightings of the same
  physical target must not inflate counts. B maps observations at image time;
  C confirms distinct targets with retained image evidence.
- Set an initial 600 SIM-second mission budget, measured from a defined start
  event; log the configured value, start/end stamps and actual wall duration.
  Time-limit, exhausted-frontier and navigation-failure exits must remain
  incomplete when fewer than six are confirmed. Budget selection is a test
  configuration, not an already verified controller capability.
- Log actual termination reason, counts by class, observations rejected,
  recoveries, path length, stop evidence and source/config hashes. Ensure no
  active goal and stopped odometry at termination; a screenshot of an active
  goal with zero distance is not a completed run.
- Run at least three fresh, paired trials per compared method with identical
  start, world, camera, budget and compute settings. Report failures too.
  Preserve bags/logs, raw images and result manifests per run.
- For this scene, zero false mission-complete declarations is mandatory. Report
  both observed/6 inventory coverage and observed/5 accessible-target recall
  (the latter is an OFFLINE evaluator metric only). Neither is interchangeable
  with full autonomous mission success.

## Evidence and status

Current run evidence is in `validation/blocked/2026-11-16/README.md`.
Manual map-coordinate probes establish local readiness; they do not implement
autonomous exploration. Map goals in those files belong to that SLAM session
and must not become production waypoints.

Historical 2026-11-15 observations: upper detour 55 s / 0 recoveries; north
approach 7 s / 0 recoveries; rubble passage 17 s / 0 recoveries. These were
manual reports with limited retained evidence, not repeated comparative trials.
Nav2 no-path rejection for a known-free northern interior goal was not tested.
Unknown-space rejection is not evidence of effective physical blockage.
