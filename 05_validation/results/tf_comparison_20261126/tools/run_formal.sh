#!/usr/bin/env bash
set -eo pipefail
TOOLS="$(cd "$(dirname "$0")" && pwd)"
C_ROOT="$(cd "$TOOLS/../../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$C_ROOT/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash"
python3 "$TOOLS/run_one.py" --condition default --run-id tf_default_01 --domain 201
python3 "$TOOLS/run_one.py" --condition restamp --run-id tf_restamp_01 --domain 202
python3 "$TOOLS/run_one.py" --condition default --run-id tf_default_02 --domain 203
python3 "$TOOLS/run_one.py" --condition restamp --run-id tf_restamp_02 --domain 204
python3 "$TOOLS/run_one.py" --condition default --run-id tf_default_03 --domain 205
python3 "$TOOLS/run_one.py" --condition restamp --run-id tf_restamp_03 --domain 206
