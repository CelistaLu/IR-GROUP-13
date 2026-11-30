#!/usr/bin/env bash
set -eo pipefail
C_ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$C_ROOT/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization"
source install/setup.bash
colcon build --base-paths "$C_ROOT/03_src/ros/g13_mission" --packages-select g13_mission --event-handlers console_cohesion+
