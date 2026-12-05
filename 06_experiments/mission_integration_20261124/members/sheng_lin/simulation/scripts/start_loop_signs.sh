#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=2
export QT_QPA_PLATFORM=xcb
export QT_SCALE_FACTOR=1
export GZ_SIM_RESOURCE_PATH="$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
exec ros2 launch nav2_bringup tb3_simulation_launch.py \
  slam:=True use_sim_time:=True x_pose:=-4.5 y_pose:=0.0 headless:=True use_composition:=False \
  params_file:="$PWD/config/tb3_demo.yaml" \
  world:="$PWD/config/underground_loop_obstacles_signs.sdf.xacro" \
  rviz_config_file:="$PWD/config/utm_nav.rviz" robot_sdf:="$PWD/config/tb3_rgb.sdf.xacro" "$@"
