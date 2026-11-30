#!/usr/bin/env bash
set -eo pipefail
C_ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
WS="$C_ROOT/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization"
source /opt/ros/jazzy/setup.bash
cd "$WS"
colcon build --base-paths src "$C_ROOT/03_src/ros/g13_mission" --executor sequential --event-handlers console_direct+
source install/setup.bash
python3 -c 'import g13_mission.node, g13_mission_logic.state_machine, g13_frontiers.frontier_selector, g13_target_register; print("Installed imports OK")'
python3 -B -m unittest discover -s "$C_ROOT/03_src/mission_control" -p 'test_*.py' -v
python3 -B -m unittest discover -s "$C_ROOT/03_src/frontiers" -p 'test_*.py' -v
python3 -B -m unittest discover -s "$C_ROOT/03_src/target_register" -p 'test_*.py' -v
python3 -B -m unittest discover -s "$C_ROOT/03_src/ros/g13_mission/tests" -p 'test_*.py' -v
