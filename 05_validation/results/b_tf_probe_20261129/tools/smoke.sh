#!/usr/bin/env bash
# Runs B's synthetic ROS API smoke test (domain 190) before the live diagnostic run.
set -eo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
python3 "$here/b_scripts/smoke_tf_probe.py" > "$here/smoke_test.log" 2>&1
status=$?
echo "smoke exit $status" >> "$here/smoke_test.log"
tail -15 "$here/smoke_test.log"
