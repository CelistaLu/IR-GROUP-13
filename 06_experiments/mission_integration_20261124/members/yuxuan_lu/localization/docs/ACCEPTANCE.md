# B integration acceptance plan

## Current evidence

As of 13 November 2026, initial offline tests passed and Yuxuan demonstrated the first branching-world integration in Ubuntu/ROS 2 Jazzy: odometry diagnostics, map generation, manually selected navigation goals, RGB images and camera-to-map TF connectivity. Yuxuan also reported a passing isolated timestamped-mapper ROS test.

The original `test_results.txt` contains offline test output only. Full build logs and the new runtime evidence should be retained separately. Real detector input, metric localisation accuracy, confirmed-target visualisation, complete mission execution and paired strategy comparisons remain pending. The complete two-test ROS smoke suite is not claimed to have passed based only on the reported single-test result.

## Acceptance sequence

| Step | Owner | Required evidence |
|---|---|---|
| Build and component tests | B | Build output, offline tests and both isolated ROS smoke cases |
| World and sensor integration | A + B | Actual images, CameraInfo, scans, measured JointState names and stamps |
| TF ownership and extrinsics | B, reviewed by A | One odometry publisher, consistent TF tree and a known-geometry projection check |
| Odometry accuracy | B | Straight, in-place rotation, arc and stationary runs; independent ground-truth error plots; a controlled noise/slip condition if included in the experiment plan |
| SLAM and navigation | B + A | Continuing map updates, short goal completion/cancellation, no competing TF publishers |
| One real sign through the full pipeline | A + B + C | Image, class/ID, camera pose, map pose at the image timestamp and C's confirmed record |
| Missing messages, missing TF and timeout | B + C; D reproduces | Explicit invalid/error output, cancellation/recovery and measured stopping evidence |
| Per-map inspection and two strategies | C leads; A + B support | Agreed per-map target list, event log and target records; missing targets with no frontier must not count as success |
| Paired runs across agreed layouts | D coordinates; all contribute | Fixed starts/seeds/parameters/budgets, equal sensing and recovery, retained failures and reproducible scores |

Analytical arc/circle unit tests do not replace simulation accuracy measurements. There is no automatic wheel-noise injection node in this package. Agree any noise/slip configuration before interpreting those results.

## Scope and handoffs

B must understand wheel odometry, TF ownership, SLAM's role, image acquisition time and camera-to-map composition. B is not responsible for replacing A's detector or C's exploration/mission state machine. Every owner tests their own module; D coordinates independent reproduction and aggregate evaluation.

Next joint milestone: detect one real sign, estimate its map position, confirm it across observations, display it and save one unique record. Map markers and confirmed-target storage are planned integration work, not completed features of this revision.

### A to B

1. A fixed map revision, target count, class definitions and physical board dimensions.
2. Actual images showing sign fronts and measured reliable viewing distance/angle ranges.
3. A detection interface providing a genuine optical-camera-relative pose, reprojection error and original image timestamp. If A instead supplies corners, explicitly assign pose estimation and update the contract before use.
4. Agreement on the normalised camera placement; update both physical sensor geometry and TF if it changes.

The original branching configuration contains three targets, one per class. Later map counts and schemas must be verified against the chosen revision. Never interpret totals across multiple maps as the required count in a single run.

### B to C

1. Consume only `valid=true` mapped observations and apply multi-frame confirmation.
2. Associate repeated views of the same physical target. If a map contains multiple targets of one class, distinguish instances rather than collapsing the class into one record.
3. Monitor odometry faults and sensor/TF timeouts. Missing feedback is not evidence of a stopped robot.
4. Store both acquisition time and confirmation time. No reachable frontier with missing targets is an incomplete mission.
5. Keep B's parameters and A's perception identical between the baseline and proposed strategies.

### D and all developers

Record code revision, map revision, launch command, parameters, seed if applicable, result and evidence paths. Reproduce each other's setup. Keep failures in the dataset. Use separate tests for repeated observations, two same-class instances if present, unreachable targets, timeouts and actual stopping.

## Offline position-error evaluation

After building, from the localisation directory:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/evaluate_targets.py \
  --records /path/to/confirmed_targets.csv \
  --truth ../../sheng_lin/simulation/config/underground_branch_signs.json \
  --alignment /path/to/independently_fixed_alignment.json \
  --tolerance 0.25 \
  --output /path/to/new_target_score.json
```

The paths are placeholders. `0.25` is an example argument, not an established marking criterion. Choose and freeze the tolerance based on sensing accuracy and mission requirements.

The alignment JSON describes `world_from_map`, for example:

```json
{"x": -2, "y": 0, "z": 0.01, "yaw": 0, "method": "describe independent alignment here"}
```

These numbers illustrate the format only. Independently verify map orientation, origin and height. The robot spawns at world height 0.01 m, whereas a planar map may use the robot plane as z=0; ignoring this difference affects 3D target error.

Ground-truth target positions belong only in offline evaluation. Do not fit alignment to the same target positions being evaluated and then claim independent accuracy. Mission success also requires appropriate termination, budget compliance and stopping evidence.

## Repository integration

The initial B implementation was pushed on `feature/b-localization` as `74a47d9`. Review later changes to A's camera, wheel separation, topic names and world selection before merging. Never assume the initial ZIP is the latest team configuration.

A suitable status statement is: "Measured-wheel odometry and timestamped sign mapping implemented; initial branching-world manual integration and a synthetic mapper test passed; real perception integration and quantitative mission evaluation pending."
