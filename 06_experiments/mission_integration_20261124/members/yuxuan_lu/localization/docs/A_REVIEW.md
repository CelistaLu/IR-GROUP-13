# Review of A's initial map and simulation snapshot

Review date: 13 November 2026. Source: `IR-GROUP-13-features-A_simulation.zip`.

This is a historical review of that specific snapshot, not a judgement of A's later commits or other team members' progress. Later map submissions must be reviewed separately. Runtime progress reported after this review is summarised in [README.md](../README.md).

The branching world is suitable for initial integration. It provides physical inspection targets and supports the intended scenario, but a world containing signs is not a complete autonomous inspection system. Exploration must support finding, identifying and recording targets rather than simply improving map coverage.

## Snapshot contents

| Item | File evidence | Finding |
|---|---|---|
| Underground branching layout | `config/underground_branch*.sdf.xacro`; 26 wall segments | Main corridor, branches, rooms and dead ends; no loop in this layout |
| Physical targets | Signed world and three `.dae` graphics | ELECTRIC, VALVE and EXIT boards, each 0.48 x 0.32 m |
| Robot sensors | `tb3_rgb.sdf.xacro` | Differential-drive TurtleBot3, 2D LiDAR, 320 x 240 RGB at 5 Hz |
| Online SLAM launch | `slam:=True` in `scripts/start_branch_signs.sh` | Mapping is intended, rather than only a saved-map/AMCL setup; a launch configuration alone is not validation |
| Navigation logs | `docs/navigation_*.txt` | Successful goals appear, but the logs do not establish which signed-world revision was used |
| Saved occupancy map | `maps/underground_branch_v1.pgm/.yaml` | A saved grid exists; it is not proof of full mission completion |
| Perception and exploration code | `src/` contains only `.gitkeep` in this snapshot | No detector or inspection state machine in the reviewed snapshot |
| Additional layouts | This initial ZIP | No separate loop or blocked-layout variant in this initial snapshot; later submissions are outside this review |

## Static geometry checks

![Plan view reconstructed from the SDF](map_review.png)

A 0.025 m raster and approximate circular clearance of 0.22 m were used. The start-connected region did not leak outside through wall gaps, and each of the three signs had sampled reachable viewpoints with unobstructed 2D sight lines.

This approximation excludes the complete swept robot footprint, sign-board collisions, vertical camera field of view, rendering and actual navigation. It does not guarantee Nav2 success or detector recall. See `map_static_checks.json`; regenerate with `scripts/review_map.py`.

## Integration findings

### Sign representation and identity

The targets are coloured graphics with text, not ArUco markers or encoded numeric IDs. This is consistent with a simple perception task, but an ArUco detector cannot recognise these graphics as markers.

A possible approach is colour-based candidate extraction, quadrilateral detection and graphic/class verification, followed by PnP with known board dimensions and CameraInfo. This is an implementation option, not a measured detector result. Switching to ArUco would require changing the assets and documented perception method.

B's initial contract uses `sign_electric`, `sign_valve` and `sign_exit`. There is one physical instance of each class in this branching snapshot. If a later map contains repeated classes, class-to-ID lookup is insufficient; instance association and interface checks need revision. A model name in the world file is not a visually observed identity.

### Camera geometry and ROS TF

In A's original SDF, camera_link has pose `(0.069, -0.047, 0.107)` and the sensor adds `(0.064, -0.047, 0.107)`. With zero rotations, these offsets compose to approximately `(0.133, -0.094, 0.214)`. The camera joint also specifies a different pose; an SDF joint pose must not be interpreted as a URDF child-link origin.

B's integration launcher normalises a temporary robot copy: the camera link is at `(0.064, -0.047, 0.107)` relative to base_link and the local sensor pose is zero. A matching robot description, optical TF and Image/CameraInfo frame IDs are provided. A's original files remain unchanged. The resulting physical view and geometric projection still require validation.

### Unique odometry and TF ownership

A's original DiffDrive publishes `/odom` and `/tf`; B's custom wheel odometry also needs these interfaces. B's temporary robot copy moves Gazebo's built-in outputs to `/sim_internal/*` and does not bridge them into the ROS runtime. Wheel actuation remains unchanged.

Custom odometry uses measured JointState wheel positions, not cmd_vel-derived pseudo-measurements or world ground truth. Wheel radius 0.033 m and separation 0.287 m follow the DiffDrive parameters. The visual wheel offsets y=+/-0.144 m imply 0.288 m separation; resolve this small discrepancy through the agreed physical model and pilot checks.

### Mapping coverage versus inspection completion

The layout spans approximately 7 m and the LiDAR maximum range is 20 m. A corridor can be mapped before its signs are visually recognisable. With 320-pixel image width and roughly 60-degree horizontal field of view, a front-facing 0.48 m board at 5 m occupies only about 27 pixels horizontally; its lettering occupies fewer pixels.

The original signs are at the corridor ends and the northern room. The southern room and upper-right spur have no target in this snapshot. C should retain unfinished inspection viewpoints/revisit candidates, or provide bounded observation actions for detections. If no revisit mechanism is implemented, frontier exhaustion with missing targets must remain incomplete, not successful.

Measure reliable detection distance and angle before choosing approach/scan rules. Arbitrarily reducing LiDAR range does not establish an improvement in inspection strategy.

The EXIT graphic is an inspection target. This implementation does not define an evacuation objective, an exit-crossing success region or a controller that follows the printed arrow. If directional guidance is claimed later, the sign placement and route semantics must be checked against the layout.

### Experimental layouts

Use this branching world for the first integration milestone. Evaluate the planned loop and blocked/dead-end layouts separately using their agreed revisions. Fix target placements and orientations per map. The baseline and proposed strategies must share environment, starting pose, random seeds where applicable, time budget and perception code.

### Ground truth and coordinate alignment

`config/underground_branch_signs.json` contains world-frame truth for scene construction and offline evaluation. Runtime search and target-localisation nodes must not load these coordinates as answers. Saved PGM files must not become priors for an unknown-environment experiment.

Map, odom and world frames are not interchangeable. A world spawn at `(-2, 0)` does not imply the same initial map coordinate. Establish map-to-world alignment independently before position-error evaluation; do not estimate it from the same target positions used for scoring.

### Documentation and provenance

Some README/UTM notes in the initial A snapshot describe the world and SLAM as future work despite newer files being present. Update status using actual evidence. `add_inspection_signs.py` also repeats imports and initialisation at the top; this is a cleanup item, not evidence that the map is unusable.

For each run, retain code and map revisions, launch command, sensor configuration, targets, outcome, evidence and failure reason. The hashes in `A_ORIGINAL_SHA256.json` describe the original reviewed files, not later upstream versions.

## Next joint milestone

Keep the branching world and complete one real-sign pipeline: detect a sign, estimate its map position and confirm a unique record. Then extend to the agreed layouts, goal reassessment and paired experiments. Full task evaluation requires A's perception, B's validated transforms and logging, C's mission logic and reproducible tests coordinated by D.
