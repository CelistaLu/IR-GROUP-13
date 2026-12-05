#!/usr/bin/env bash
# Relocate frozen tests together with their historical fixtures in a temporary layout.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
base="$root/06_experiments/mission_integration_20261124"
b="$base/members/yuxuan_lu/localization"
a="$base/a_live_continuous/members/sheng_lin/simulation/vision"
export PYTHONDONTWRITEBYTECODE=1
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
mkdir "$tmp/c"
cp -R 03_src "$tmp/c/"
ln -s "$root/05_validation" "$tmp/c/05_validation"
ln -s "$base/members/sheng_lin" "$tmp/sheng_lin"
for s in frontiers mission_control target_register; do
  PYTHONPATH="$tmp/c/03_src" python3 -m unittest discover -s "$tmp/c/03_src/$s"
done
PYTHONPATH="$b/src/g13_localization" python3 -m unittest discover -s "$b/tests"
PYTHONPATH="$a" python3 -m unittest discover -s "$a" -p test_sign_detector.py
