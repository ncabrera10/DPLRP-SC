#!/bin/bash
# Sensitivity runs of P-PS-G, one setting after the other. For P-MS-G: POLICY=P-MS-G ./run_sensitivity.sh
# About 3 hours per setting. Running it again continues where it stopped.
# Instances without a first plan fail quickly and are listed in runs.csv.
#
# Usage: ./run_sensitivity.sh [extra options for every setting, for example --limit 2]
set -uo pipefail
cd "$(dirname "$0")"
policy="${POLICY:-P-PS-G}"

run() {
  local label="$1"
  shift
  echo "=== $label"
  ./run_experiments.py "$label" --size 30 --size 50 --size 100 --policy "$policy" "$@"
}

run sensitivity-parking-10 --parking-minutes 10 "$@"
run sensitivity-parking-15 --parking-minutes 15 "$@"
run sensitivity-no-walking --no-walking "$@"
run sensitivity-one-worker-more --extra-workers 1 "$@"
run sensitivity-one-worker-fewer --extra-workers -1 "$@"
