#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="$PWD/src/g13_localization${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m unittest discover -s tests -v
