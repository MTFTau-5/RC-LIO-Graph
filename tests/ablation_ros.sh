#!/bin/bash
# Run from the project root after sourcing ROS Jazzy and the FAST-LIO workspace.
set -e
input=$(realpath "${1:-build/v15/phase}")
out=${2:-build/ablation}
mkdir -p "$out"/{graph,shadow}
sha256sum build/lixvo_node build/frontend/install/fast_lio/lib/fast_lio/fastlio_mapping > "$out/ros.sha256"
for mode in graph shadow; do
  for f in "$input"/*_raw.npz "$input"/*_truth.csv; do
    ln -s "$f" "$out/$mode/"
  done
done
replay() {
  /usr/bin/python3 tests/field_ros.py "$out/$1" --optimizer "$1" --capture --domain "$2" "${@:3}" >>"$out/$1/run.log" 2>&1
}
replay graph 130 --map-only
ln -s ../graph/ros_reference.map "$out/shadow/ros_reference.map"
for side in north south east west; do
  replay graph 130 --ros-map --sides "$side" & a=$!
  replay shadow 140 --ros-map --sides "$side" & b=$!
  wait "$a"
  wait "$b"
done
