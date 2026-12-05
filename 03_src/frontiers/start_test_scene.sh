#!/usr/bin/env bash
set -e
project="$(cd "$(dirname "$0")/../../.." && pwd)"
alias_dir="$(mktemp -d /tmp/ir_frontier_XXXXXX)"
ln -s "$project/sheng_lin/simulation" "$alias_dir/simulation"
ln -s "$project/C_Exploration_Mission" "$alias_dir/c"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-89}"
export GZ_PARTITION="${GZ_PARTITION:-ir_frontier_test}"
bash "$alias_dir/simulation/scripts/start_branch_signs.sh" headless:=False \
 params_file:="$alias_dir/c/04_config/frontier_nav_tf.yaml" \
 rviz_config_file:="$alias_dir/simulation/config/wsl_nav.rviz" "$@"
