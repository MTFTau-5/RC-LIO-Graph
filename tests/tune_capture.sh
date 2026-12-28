#!/bin/bash
# Source Jazzy and build/frontend/install/setup.bash first. Input is a fresh
# directory with the mapping and four query NPZ recordings and truth CSVs.
set -e
folder=${1:?missing input directory}
sha256sum build/lixvo_node config/indoor.yaml > "$folder/capture.sha256"
/usr/bin/python3 tests/field_ros.py "$folder" --map-only --capture --domain 155 >"$folder/run.log" 2>&1
domain=161
pids=()
for route in north south east west; do
  /usr/bin/python3 tests/field_ros.py "$folder" --ros-map --capture --sides "$route" --domain "$domain" >"$folder/$route.log" 2>&1 &
  pids+=("$!")
  ((domain+=1))
done
for pid in "${pids[@]}"; do wait "$pid"; done
