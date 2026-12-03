#!/usr/bin/env bash
# Ubuntu/Jazzy replay of the pinned ABC pilot in a fresh directory.
set -eo pipefail
if [[ $# -ne 1 ]]; then
  echo "Usage: bash scripts/start_abc_local.sh /absolute/path/to/NEW_WORK_DIRECTORY" >&2
  exit 2
fi
ABC_SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ABC_REPO="$(git -C "$ABC_SCRIPT_DIR" rev-parse --show-toplevel)"
ABC_WORK="$(realpath -m "$1")"
if [[ -e "$ABC_WORK" ]]; then
  echo "Output already exists; choose a new directory: $ABC_WORK" >&2
  exit 2
fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS 2 Jazzy is required" >&2
  exit 2
fi
command -v xvfb-run >/dev/null || { echo 'Install xvfb and xauth first' >&2; exit 2; }
for ABC_PIN in ea4a210d1a1e2c88aa603d8e402f8e90d78812e9 38766d69e7a579fe102b39776d63cd57ca2e5015 b66dd8a2eaf135e59f0d1cda3b27be0b9c0cff2b; do
  git -C "$ABC_REPO" cat-file -e "$ABC_PIN^{commit}" 2>/dev/null || git -C "$ABC_REPO" fetch --no-tags origin "$ABC_PIN"
done
mkdir -p "$ABC_WORK/C"
git -C "$ABC_REPO" archive b66dd8a2eaf135e59f0d1cda3b27be0b9c0cff2b 03_src | tar -x -C "$ABC_WORK/C"
ABC_INTEGRATION="$ABC_WORK/C/06_experiments/mission_integration_20261124"
mkdir -p "$ABC_INTEGRATION/a_live"
git -C "$ABC_REPO" archive 38766d69e7a579fe102b39776d63cd57ca2e5015 members/yuxuan_lu/localization | tar -x -C "$ABC_INTEGRATION"
git -C "$ABC_REPO" archive ea4a210d1a1e2c88aa603d8e402f8e90d78812e9 members/sheng_lin/simulation | tar -x -C "$ABC_INTEGRATION"
git -C "$ABC_REPO" archive ea4a210d1a1e2c88aa603d8e402f8e90d78812e9 members/sheng_lin/simulation/vision | tar -x -C "$ABC_INTEGRATION/a_live"
ABC_B="$ABC_INTEGRATION/members/yuxuan_lu/localization"
for ABC_FILE in prepare_abc_harness.py run_abc_integration.py abc_integration_probe.py; do
  cp "$ABC_SCRIPT_DIR/$ABC_FILE" "$ABC_B/scripts/$ABC_FILE"
done
source /opt/ros/jazzy/setup.bash
cd "$ABC_B"
colcon build --base-paths src "$ABC_WORK/C/03_src/ros/g13_mission" --executor sequential
source install/setup.bash
bash scripts/test_offline.sh
python3 scripts/prepare_abc_harness.py --c-root "$ABC_WORK/C" --output "$ABC_WORK/adapter"
xvfb-run -a -s '-screen 0 1280x720x24' python3 scripts/run_abc_integration.py --c-root "$ABC_WORK/C" --output "$ABC_WORK/results"
