#!/usr/bin/env bash
# Record the topics perception.eval needs from a simulator run (Linux machine with the campus-delivery-robot sim).
#
#   source install/setup.bash                       # in campus-delivery-robot
#   ros2 launch cart_bringup campus.launch.py lighting:=day &   # or run tests/campus_perception_eval.py
#   bash eval/record_sim.sh /data/bags/sim_day_$(date +%Y%m%d_%H%M)
#
# Bags never go in git. A simulator bag holds no camera topic, so it holds no images of anyone.
set -euo pipefail
out="${1:?usage: record_sim.sh OUTPUT_DIR}"
exec ros2 bag record -s mcap --use-sim-time -o "$out" \
  /ground_truth /sim/pedestrians \
  /scan /perception/obstacles /perception/safety /perception/stop /route_follower/progress
