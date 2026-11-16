#!/usr/bin/env bash
# Read-only diagnostics. Run AFTER starting B's simulation in another terminal.
set +u
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u
check() {
  printf '\n%s\n' "$*"
  timeout 8 "$@" || echo 'CHECK FAILED or timed out: inspect this item before continuing.'
}
check ros2 node list
check ros2 topic info /odom --verbose
check ros2 topic echo /joint_states --once
check ros2 topic echo /inspection_camera/camera_info --once
check ros2 topic echo /inspection_camera/image --field header --once
check ros2 topic echo /diagnostics --once
# tf2_echo streams forever; timeout here is expected if transforms printed correctly.
check ros2 run tf2_ros tf2_echo odom base_footprint
check ros2 run tf2_ros tf2_echo map inspection_camera_optical_frame
check ros2 lifecycle get /slam_toolbox
