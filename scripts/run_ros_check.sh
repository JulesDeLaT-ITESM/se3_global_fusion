#!/usr/bin/env bash
# End-to-end check of fusion_node through ROS, without running Leg-KILO live:
# the bag's GNSS topics come from ros2 bag play, the LIO from a lossless
# benchmark_bag CSV republished as /Odometry (scripts/play_lio_csv.py).
#
#   run_ros_check.sh <bag_dir> <benchmark.csv> <sensor_to_epoch_offset_s> <tag> [rate] [ros args...]
#
# Output: deliverables/csv/ros_<tag> in the offline_filter formats, plus the
# /diagnostics stream; score with scripts/eval_fusion.py. DUR=<s> caps the
# playback, START=<s> skips into the bag, LIO_LATENCY=<s> shifts the LIO.
PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG=$1; LIO=$2; OFF=$3; TAG=$4; RATE=${5:-6}; shift 5 2>/dev/null || shift $#
BIN="${FUSION_NODE:-$PKG/../../build/se3_global_fusion/fusion_node}"
O=$PKG/deliverables/csv/ros_$TAG; rm -rf "$O"; mkdir -p "$O"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}   # stay off anything else running

"$BIN" --ros-args --params-file "$PKG/config/demo.yaml" \
  -p csv_dir:="$O" -p lio_time_offset_s:="$OFF" "$@" > "$O/node.log" 2>&1 &
NODE=$!
# LIO_LATENCY: when a LIO pose is published relative to the GNSS stamp of the
# same instant. -0.06 is what the live chain measured (the fix arrives later).
python3 "$PKG/scripts/play_lio_csv.py" "$LIO" "$OFF" "${LIO_LATENCY:--0.06}" > "$O/player.log" 2>&1 &
LP=$!
ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --field status > "$O/diag.log" 2>&1 &
DG=$!
sleep 3
# The player's /clock runs on even when reading the lidar-heavy chunks falls
# behind, so data can lag it by tens of seconds at several times real time.
# The LIO is paced on delivered fixes to match; /diagnostics will still read
# the lag as stale input, which on a vehicle it would be.
${DUR:+timeout --signal=INT $DUR} ros2 bag play "$BAG" --storage mcap --clock 100 --rate "$RATE" \
  ${START:+--start-offset $START} --topics /sbg/gps_pos /sbg/gps_vel /sbg/ekf_nav /sbg/ekf_quat \
  > "$O/play.log" 2>&1
sleep 3
# Background jobs of a script ignore SIGINT, and rclpy does not exit on TERM.
kill -INT $NODE; kill -9 $LP; kill -TERM $DG; wait
grep -E "initialized|origin|re-anchored" "$O/node.log"
echo "output: $O"
