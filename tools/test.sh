#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
base="$root/06_experiments/mission_integration_20261124"
b="$base/members/yuxuan_lu/localization"
export PYTHONDONTWRITEBYTECODE=1
for s in frontiers mission_control target_register; do
  PYTHONPATH="$root/03_src" python3 -m unittest discover -s "$root/03_src/$s"
done
PYTHONPATH="$b/src/g13_localization" python3 -m unittest discover -s "$b/tests"
for detector in a_live a_live_continuous; do
  vision="$base/$detector/members/sheng_lin/simulation/vision"
  PYTHONPATH="$vision" python3 -m unittest discover -s "$vision" -p test_sign_detector.py
done
