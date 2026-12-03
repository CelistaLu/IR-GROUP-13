#!/usr/bin/env bash
set -e
source 06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
for suite in mission_control frontiers target_register ros/g13_mission/tests; do
    echo "Suite $suite"
    python3 -B -m unittest discover -s "03_src/$suite" -p 'test_*.py' -v || echo "Suite exit $?"
done
