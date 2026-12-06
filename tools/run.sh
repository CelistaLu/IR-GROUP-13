#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 4 || ! "$1" =~ ^(branch|loop|blocked)$ || ! "$2" =~ ^(baseline|proposed)$ || ! "$3" =~ ^[a-zA-Z][a-zA-Z0-9_]*$ || ! "$4" =~ ^[0-9]{1,3}$ ]]; then
  echo "Usage: bash tools/run.sh SCENE POLICY NEW_RUN_ID UNUSED_DOMAIN" >&2
  exit 2
fi
bash 03_src/ros/g13_mission/scripts/live.sh --test search --motion-validation --scene "$1" --strategy "$2" --detector continuous --record-slam-inputs --run-id "$3" --domain "$4" --log-root "$PWD/live_logs"
python3 05_validation/results/c_freeze_20261203_v4/check_c_freeze.py --submission --log "live_logs/$3" --results "results/$3"
