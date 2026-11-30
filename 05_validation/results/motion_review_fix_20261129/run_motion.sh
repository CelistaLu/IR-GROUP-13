#!/usr/bin/env bash
# Usage: run_motion.sh RUN_ID SCENE DOMAIN [extra harness args]
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
c="$(cd "$here/../../.." && pwd)"
mkdir -p "$here/runs"
python3 -u -B "$here/step_watch.py" > "$here/runs/${1}_clock_steps.txt" &
watch=$!
bash "$c/03_src/ros/g13_mission/scripts/live.sh" --test search --motion-validation --scene "$2" \
  --run-id "$1" --domain "$3" --log-root "$here/runs" --wall-limit 1200 "${@:4}" \
  > "$here/runs/${1}_harness.log" 2>&1
status=$?
kill "$watch" 2>/dev/null
wait "$watch" 2>/dev/null
echo "harness exit $status"
