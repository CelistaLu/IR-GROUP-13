#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
exec bash scripts/start_branch.sh robot_sdf:="$PWD/config/tb3_rgb.sdf.xacro" "$@"
