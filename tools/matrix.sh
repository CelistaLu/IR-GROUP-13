#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
prefix="${1:?Supply a new prefix}"
domain="${2:?Supply the first of 36 unused domains}"
[[ "$domain" =~ ^[1-9][0-9]?$ ]] && ((domain<=66)) || { echo 'Start at domain 1 to 66' >&2; exit 2; }
for scene in branch loop blocked; do
  for trial in 1 2 3 4 5 6; do
    for strategy in baseline proposed; do
      id="${prefix}_${scene}_${strategy}_${trial}"
      bash tools/run.sh "$scene" "$strategy" "$id" "$domain"
      python3 tools/score_run.py "results/$id"
      domain=$((domain+1))
    done
  done
done
