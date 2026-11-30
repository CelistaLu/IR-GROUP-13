#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
c="$(cd "$here/../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$c/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash"
src="$c/03_src"
links="$(mktemp -d)"
ln -s "$src/mission_control" "$links/g13_mission_logic"
ln -s "$src/frontiers" "$links/g13_frontiers"
ln -s "$src/target_register" "$links/g13_target_register"
ln -s "$src/ros/g13_mission/g13_mission" "$links/g13_mission"
export PYTHONPATH="$links:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
python3 -c 'import g13_mission.node; print(g13_mission.node.__file__)'
for suite in mission_control frontiers target_register ros/g13_mission/tests; do
    python3 -B -m unittest discover -s "$src/$suite" -v
done