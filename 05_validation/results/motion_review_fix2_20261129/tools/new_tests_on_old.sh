#!/usr/bin/env bash
set -o pipefail
c="/workspace/IR_project/C_Exploration_Mission"
tmp="$(mktemp -d)"
cp -r "$c/05_validation/results/motion_review_fix2_20261129/before/03_src" "$tmp/03_src"
for f in frontiers/test_revisit.py frontiers/test_wall_view.py mission_control/test_sign_motion.py \
         mission_control/test_state_machine.py ros/g13_mission/tests/test_action_adapter.py; do
    cp "$c/03_src/$f" "$tmp/03_src/$f"
done
source /opt/ros/jazzy/setup.bash
source "$c/06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/setup.bash"
links="$(mktemp -d)"
ln -s "$tmp/03_src/mission_control" "$links/g13_mission_logic"
ln -s "$tmp/03_src/frontiers" "$links/g13_frontiers"
ln -s "$tmp/03_src/target_register" "$links/g13_target_register"
ln -s "$tmp/03_src/ros/g13_mission/g13_mission" "$links/g13_mission"
export PYTHONPATH="$links:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1
for suite in mission_control frontiers ros/g13_mission/tests; do
    python3 -B -m unittest discover -s "$tmp/03_src/$suite" 2>&1 | grep -E "^(FAIL|ERROR):|^Ran|^OK|^FAILED"
done
rm -rf "$tmp" "$links"
