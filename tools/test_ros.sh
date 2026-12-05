#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
i="$PWD/06_experiments/mission_integration_20261124"
source "$i/members/yuxuan_lu/localization/install/setup.bash"
a="$i/a_live_continuous/members/sheng_lin/simulation/vision"
export PYTHONDONTWRITEBYTECODE=1
PYTHONPATH="$a:$PYTHONPATH" python3 -m unittest discover -s "$a" -p test_sign_pose.py
python3 -m unittest discover -s 03_src/ros/g13_mission/tests
