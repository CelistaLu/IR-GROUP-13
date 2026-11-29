#!/usr/bin/env bash
# Re-creates the derived outputs in this folder from the archived TF comparison data.
# The idle clock watch itself is run separately: python3 clock_watch.py 150
set -e
here="$(cd "$(dirname "$0")" && pwd)"
results="$(dirname "$here")"
cd "$results"
python3 "$here/log_clock_steps.py" tf_comparison_20261126/tf_*/launch.log > "$here/launch_log_clock_steps.txt"
python3 "$here/rtf.py" tf_comparison_20261126/tf_default_diag_01_tf_receipts.jsonl \
  tf_comparison_20261126/tf_restamp_diag_01_tf_receipts.jsonl > "$here/sim_vs_monotonic.txt"
{ dpkg-query -W ros-jazzy-slam-toolbox ros-jazzy-rclcpp ros-jazzy-nav2-controller; uname -r; } > "$here/package_versions.txt"
