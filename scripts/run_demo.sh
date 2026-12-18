#!/usr/bin/env bash
# Offline DEMO: replay the Porsche bag through Leg-KILO + the SE(3) fusion node,
# logging CSVs for the figures.
#
#   run_demo.sh [bag_dir] [rate] [tag] [wall_seconds] [start_offset_s]
#
# wall_seconds caps the playback for smoke tests; empty means play the whole
# bag. start_offset_s skips into the bag, e.g. past the INS convergence point.
#
# Leg-KILO is the bottleneck, not the player; RATE above ~1.0 will drop frames
# on this bag. Use RATE=1.0 for the numbers that go in the report.
set -eo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_DIR="${1:?usage: run_demo.sh <bag_dir> [rate] [tag] [wall_seconds] [start_offset_s] [lio_time_offset]}"
RATE="${2:-1.0}"
TAG="${3:-$(date +%Y%m%d_%H%M%S)}"
WALL_SECONDS="${4:-}"
START_OFFSET="${5:-0}"
# Ouster sensor clock -> epoch offset for this bag; see estimate_time_offset.py.
LIO_TIME_OFFSET="${6:-1786648950.842754}"

CSV_DIR="$PKG_DIR/deliverables/csv/$TAG"
FIG_DIR="$PKG_DIR/deliverables/figures/$TAG"
mkdir -p "$CSV_DIR" "$FIG_DIR"

# Our own copy (loop closure off); Leg-KILO's tree stays read-only.
KILO_CFG="${KILO_CFG:-$PKG_DIR/config/porsche_ouster_demo.yaml}"

[[ -d $BAG_DIR ]] || { echo "bag dir not found: $BAG_DIR" >&2; exit 1; }

# Refuse to start on top of a previous run. Leftover os_replay/legkilo nodes
# publish onto the same topics, and Leg-KILO then aborts in encodeKey() on the
# resulting garbage cloud. os_replay in particular does not match a "legkilo"
# or "bag play" pattern and survived several manual cleanups.
# pgrep -x matches the executable name only. Matching against full command
# lines (-f) also matches any shell that merely mentions these names -- such as
# the one launching this script -- and the guard then blocks itself.
# pgrep -x matches comm, which the kernel truncates to 15 characters, so
# "component_container_mt" never matches and a leftover container slips through.
# It is matched by its full path instead, which no shell command line carries.
# The trailing `|| true` matters: pgrep exits 1 when it finds nothing, which is
# the good case, and under `set -e` a bare assignment would kill the script.
stale=$( { pgrep -x 'os_replay|legkilo_node|fusion_node' || true
           pgrep -f '/rclcpp_components/component_container_mt' || true; } | sort -u)
if [[ -n $stale ]]; then
  echo "Refusing to start: ROS processes from a previous run are still alive:" >&2
  ps -o pid,etime,args -p $stale >&2
  echo "Kill them first (kill -9 $(echo "$stale" | tr '\n' ' '))" >&2
  exit 1
fi

# ROS Humble with the Leg-KILO and sbg_driver overlays.
source "${SE3_ROS_ENV:?set SE3_ROS_ENV to a ROS Humble + Leg-KILO/SBG overlay setup script}"
export MESA_GL_VERSION_OVERRIDE=4.6 MESA_GLSL_VERSION_OVERRIDE=460

pids=()
cleanup() {
  trap - EXIT INT TERM
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "== Leg-KILO =="
ros2 launch legkilo legkilo_go1_velodyne.py config_file:="$KILO_CFG" & pids+=($!)

echo "== Ouster raw-packet decoder =="
# metadata:= is required whenever START_OFFSET > 0. /ouster/metadata is a single
# message at bag start, so any offset skips it and the replay component then
# waits forever for sensor config and never emits a point cloud. The file is the
# same message, extracted once by scripts/extract_metadata.py.
ros2 launch ouster_ros replay.launch.xml \
  bag_file:=b viz:=false proc_mask:="PCL|IMU" organized:=false \
  metadata:="$PKG_DIR/config/ouster_metadata.json" \
  min_range:=1.0 max_range:=150.0 & pids+=($!)
# NOTE: do NOT set timestamp_mode:=TIME_FROM_ROS_TIME here. Leg-KILO deskews
# with the Ouster per-point sensor timestamps (lidar_type 2, time_scale 1e-9);
# forcing ROS time corrupts the deskewing and the LIO solution diverges within
# a couple of minutes. The resulting sensor-vs-epoch clock offset is handled by
# lio_time_offset_s in the fusion node instead (scripts/estimate_time_offset.py).

echo "== SE(3) fusion =="
# The installed Leg-KILO predates the odom_topic setting and still publishes
# /Odometry; a current build with car_kilo_vehicle.yaml publishes /lio/odometry.
ros2 launch se3_global_fusion demo.launch.py csv_dir:="$CSV_DIR" \
  lio_topic:="${LIO_TOPIC:-/Odometry}" \
  lio_time_offset_s:="$LIO_TIME_OFFSET" & pids+=($!)

sleep 8

echo "== playback: $BAG_DIR at ${RATE}x, offset ${START_OFFSET}s, cap ${WALL_SECONDS:-none} =="
# `timeout` rather than a rosbag2 flag: --playback-duration is not in Humble.
cap=()
[[ -n $WALL_SECONDS ]] && cap=(timeout --signal=INT "$WALL_SECONDS")

# Only the topics the pipeline consumes, so the other ~15 M of the bag's
# 20.9 M messages (/imu/data, /imu/velocity, most of /sbg/*, /imu/temp...) are
# never deserialized or published. Add /sbg/ekf_nav /sbg/ekf_quat for
# use_ins_pose.
#
# /tf is deliberately excluded: the bag's own /tf carries the SBG's
# odom -> imu_link, which would collide with Leg-KILO's odom -> base_link and
# corrupt the TF tree this DEMO is supposed to demonstrate.
#
# read-ahead holds decoded messages in RAM; 2000 keeps the player fed without
# competing with Leg-KILO for the 11 GB WSL allowance on a 16 GB host.
# Fail fast on a diverged LIO. The bag starts with the vehicle stationary, so
# a healthy run covers tens of metres in the first 45 s; a diverged one covers
# hundreds and only aborts in encodeKey() minutes later. Catching it here costs
# a minute instead of eight.
( sleep 75
  python3 - "$CSV_DIR/lio.csv" <<'SANITY'
import sys
import numpy as np
try:
    d = np.genfromtxt(sys.argv[1], delimiter=',', names=True, invalid_raise=False)
    t, P = d['t'], np.stack([d['x'], d['y'], d['z']], axis=1)
    m = t - t[0] <= 45.0
    disp = np.linalg.norm(P[m][-1] - P[0])
    print(f"[sanity] displacement in first 45 s: {disp:.1f} m", flush=True)
    sys.exit(3 if disp > 400.0 else 0)
except SystemExit:
    raise
except Exception as e:
    print(f"[sanity] skipped: {e}", flush=True)
SANITY
  if [[ $? -eq 3 ]]; then
    echo "!! LIO DIVERGED (see [sanity] above) -- aborting run" >&2
    pkill -INT -f 'ros2 bag play' 2>/dev/null || true
    pkill -x -INT legkilo_node 2>/dev/null || true
  fi ) &
pids+=($!)

# Abort the playback if Leg-KILO dies, instead of letting the player grind on
# for an hour producing nothing. The node is watched by name: its ros2 launch
# wrapper stays alive after the node aborts, so watching the wrapper's PID
# reports healthy while nothing is being processed.
( while ! pgrep -f '[l]egkilo_node' >/dev/null; do sleep 2; done
  while pgrep -f '[l]egkilo_node' >/dev/null; do sleep 5; done
  echo "!! Leg-KILO exited -- stopping playback" >&2
  pkill -INT -f '[r]osbag2_player' 2>/dev/null || true ) &
pids+=($!)

set +e
"${cap[@]}" ros2 bag play "$BAG_DIR" --storage mcap --clock --rate "$RATE" \
  --read-ahead-queue-size 2000 --start-offset "$START_OFFSET" \
  --topics /ouster/metadata /ouster/lidar_packets /ouster/imu_packets /sbg/gps_pos /sbg/gps_vel
set -e
echo "playback done; letting the pipeline drain"
sleep 15

cleanup
"$PKG_DIR/scripts/plot_results.py" "$CSV_DIR" "$FIG_DIR"
echo "CSV: $CSV_DIR"
echo "FIG: $FIG_DIR"
