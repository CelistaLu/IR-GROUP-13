# Reproduction and evidence notes

## Original runtime

Working directory in Ubuntu: `~/G13_Integrated/members/yuxuan_lu/localization`.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
bash scripts/start_with_a.sh
```

Run runtime diagnostics in a second terminal after discovery completes. In the tested guest, the script's `set -u` was changed to `set +u` because ROS setup referenced an unset optional variable:

```bash
sed -i 's/^set -u$/set +u/' scripts/runtime_check.sh
bash scripts/runtime_check.sh
```

This is the tested workaround, not a comprehensive redesign. A maintained version can scope nounset suppression to environment setup. TF checks stream indefinitely and are intentionally bounded by 8 s; inspect transform output before interpreting the generic failure label. Topic discovery initially failed and later recovered after `ros2 daemon stop` / `ros2 daemon start`; causation was not isolated.

Stop the previous launch before starting navigation. Use a NEW run ID; do not reuse nav_01 because the recorder rejects existing output directories.

```bash
bash scripts/start_with_a.sh navigation:=true record:=true run_id:=nav_NEW
```

The tested goals, in order, were `(0.5,0)`, `(0.5,0)`, `(100,100)`, `(0.5,0)` in frame map with identity orientation. Their action logs are retained. Numeric action errors are recorded as observed; the outside-map diagnosis is supported by the planner log, rather than inferred only from code 204.

Synthetic test:

```bash
ROS_DOMAIN_ID=113 python3 scripts/ros_smoke.py
```

Verify domain 113 is unused before repeating. Do not inject synthetic detections into the simulation domain.

Map save:

```bash
ros2 run nav2_map_server map_saver_cli -f PATH/nav_NEW --ros-args -p use_sim_time:=true
```

## Analysis

`reproduce_analysis.py` reads the included `evidence/` tree and writes a generated report/figures subdirectory. Requirements: Python 3 and Pillow; chart font currently uses Windows Arial at `C:/Windows/Fonts/arial.ttf` (adjust fontpath for Linux). CSV parsing, calculations and hashes use the Python standard library. It never modifies raw evidence.

Path length is the unfiltered sum of Euclidean increments in odom x/y. Recording duration is final minus initial odometry simulation stamp. Map validity is count(map_valid=True)/total rows. Grid areas are recorder outputs and do not have an independent ground-truth denominator. Last valid map-to-goal distance is descriptive, not a validated ground-truth error. The motion plots use the entire run, including idle time. The saved map is enlarged with nearest-neighbour sampling.

The original metadata remains unchanged. It has status recording even after manual shutdown because the upstream implementation does not finalize status. A `.log~` backup is retained in raw evidence; the active navigation_01.log supports the four actions. Missing source revision, full shutdown log and screenshot evidence are limitations, not reconstructed records.

`SHA256SUMS.txt` hashes every deliverable file except itself. The exported archive's own hash is recorded in `input_archive_sha256.txt`.
