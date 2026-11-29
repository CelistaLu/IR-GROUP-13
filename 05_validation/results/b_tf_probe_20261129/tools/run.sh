#!/usr/bin/env bash
# Entry point: source ROS and the shared workspace (same as live.sh), then run the wrapper.
set -eo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
C_ROOT="$(cd "$here/../../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$C_ROOT/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash"
python3 "$here/run_default_probe.py"
