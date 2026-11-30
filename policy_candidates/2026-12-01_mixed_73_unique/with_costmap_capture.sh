#!/bin/bash
# Start an independent subscriber in the simulation's isolated DDS domain.
set -eo pipefail
runner=$1
shift
output=$3
domain=$4
here=$(dirname "$0")
(
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="file://${TEAM_REPO:-$HOME/team-official-fixed1122}/experiments/2026-11-19_pair_7_103/cyclone.xml"
  export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  exec nice -n 8 python3 "$here/costmap_capture.py" "$output"
) >"$here/costmap-$(basename "$output").log" 2>&1 &
recorder=$!
trap 'kill "$recorder" 2>/dev/null || true; wait "$recorder" 2>/dev/null || true' EXIT
bash "$runner" "$@"
