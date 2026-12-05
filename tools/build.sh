#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$root/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization"
colcon build --base-paths src "$root/03_src/ros/g13_mission"
