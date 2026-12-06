#!/usr/bin/env bash
set -e
root="$(cd "$(dirname "$0")/../.." && pwd)"
layout="${1:?choose loop or obstacles}"
shift
case "$layout" in
  loop) script=start_loop.sh ;;
  obstacles) script=start_loop_obstacles.sh ;;
  *) echo 'Expected loop or obstacles' >&2; exit 2 ;;
esac
alias_dir="$(mktemp -d /tmp/ir_layout_XXXXXX)"
trap 'rm -f -- "$alias_dir/simulation" "$alias_dir/c"; rmdir -- "$alias_dir"' EXIT
ln -s "$root/06_experiments/mission_integration_20261124/members/sheng_lin/simulation" "$alias_dir/simulation"
ln -s "$root" "$alias_dir/c"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-97}"
export GZ_PARTITION="${GZ_PARTITION:-ir_layout_test}"
bash "$alias_dir/simulation/scripts/$script" headless:=False \
  params_file:="$alias_dir/c/04_config/frontier_nav_tf.yaml" \
  rviz_config_file:="$alias_dir/c/04_config/loop_validation.rviz" "$@"
