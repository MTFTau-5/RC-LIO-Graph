#!/bin/bash
# Reuse exactly the same recorded frontend for every backend experiment.
set -euo pipefail
out=${1:-build/ablation}
for route in mapping north south east west; do
  test -s "$out/graph/$route.scans" || { echo "Missing $route.scans" >&2; exit 1; }
done
printf '%s\n' all no_roi no_fill no_coarse no_recount no_reg loop00 loop01 loop10 \
  cap_roi cap_no_roi sparse_on sparse_off | xargs -P "${JOBS:-5}" -n 1 bash -ec '
    echo "Rebuilding $1"
    build/lixvo_ablation "$0/graph" "$0/$1" "$1"
  ' "$out"
for arm in coarse_query_off sparse_query_off; do
  build/lixvo_ablation "$out/graph" "$out/$arm" "$arm"
done
