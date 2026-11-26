#!/usr/bin/env bash
set -eo pipefail
C_ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$C_ROOT/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash"
exec xvfb-run -a -s '-screen 0 1280x720x24' python3 "$C_ROOT/03_src/ros/g13_mission/scripts/run_live_test.py" "$@"
