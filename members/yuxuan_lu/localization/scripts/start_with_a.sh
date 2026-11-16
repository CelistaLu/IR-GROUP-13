#!/usr/bin/env bash
set -e
set +u  # ROS setup scripts may reference unset environment variables.
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
if [[ ! -f install/setup.bash ]]; then
  echo "Build first: colcon build --symlink-install --base-paths src" >&2
  exit 1
fi
source install/setup.bash
set -u
SIMULATION_DIR="${IR13_SIMULATION_DIR:-$(pwd)/../../sheng_lin/simulation}"
if [[ ! -d "$SIMULATION_DIR" ]]; then
  echo "A simulation directory missing. See docs/THREE_MAP_INTEGRATION.md." >&2
  exit 1
fi
exec ros2 launch g13_localization with_a_simulation.launch.py simulation_dir:="$SIMULATION_DIR" "$@"
