#!/usr/bin/env bash
set -eo pipefail
TOOLS="$(cd "$(dirname "$0")" && pwd)"
C_ROOT="$(cd "$TOOLS/../../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$C_ROOT/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash"
python3 "$TOOLS/run_one.py" --condition default --run-id tf_default_diag_01 --domain 207 --diagnostic
python3 "$TOOLS/run_one.py" --condition restamp --run-id tf_restamp_diag_01 --domain 208 --diagnostic
