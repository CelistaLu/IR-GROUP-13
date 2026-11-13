#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
if [[ ! -f install/setup.bash ]]; then
  echo "Build first: colcon build --symlink-install --base-paths src" >&2
  exit 1
fi
source install/setup.bash
set -u
SIMULATION_DIR="$(cd ../../sheng_lin/simulation && pwd)"
exec ros2 launch g13_localization with_a_simulation.launch.py simulation_dir:="$SIMULATION_DIR" "$@"
