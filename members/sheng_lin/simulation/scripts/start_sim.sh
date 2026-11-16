#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=2
export QT_QPA_PLATFORM=xcb
export QT_SCALE_FACTOR=1
exec ros2 launch nav2_bringup tb3_simulation_launch.py \
  headless:=True use_composition:=False \
  params_file:="$PWD/config/tb3_demo.yaml" \
  world:="$PWD/config/tb3_software.sdf.xacro" \
  rviz_config_file:="$PWD/config/utm_nav.rviz" "$@"
