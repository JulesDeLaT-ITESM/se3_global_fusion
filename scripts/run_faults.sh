#!/usr/bin/env bash
# Fresh, duration-matched clean/fault pairs; runs serially under the harness lock.
set -eo pipefail
source "${SE3_ROS_ENV:?set SE3_ROS_ENV to a ROS Humble + KILO/SBG overlay setup script}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
OUT=${1:?fresh output directory}
shift
mkdir "$OUT"
OUT=$(realpath "$OUT")
# With no extra args retain the historical 3/2 profile. Plan A commands supply
# explicit 1/1 overrides; the actual resolved settings are saved in run.json.
for scenario in lio_restart gnss30 gnss120 gnss_jump ins_restart heading_loss lio1 lio5 time_jump duplicates out_of_order all_stale; do
  duration=60
  at=20
  start=2440
  case "$scenario" in
    gnss120) duration=240 ;;
    gnss30|time_jump|all_stale) duration=120 ;;
    ins_restart) start=2820; duration=90 ;;
    heading_loss) at=5 ;;
  esac
  control=$OUT/clean_${start}_${duration}
  if [ ! -d "$control" ]; then
    python3 "$ROOT/scripts/fault_harness.py" clean "$control" \
      --start "$start" --duration "$duration" --fault-at "$at" --robustness --correction-guard "$@"
    python3 "$ROOT/scripts/fault_metrics.py" "$control" "$control" --correction-guard
  fi
  python3 "$ROOT/scripts/fault_harness.py" "$scenario" "$OUT/$scenario" \
    --start "$start" --duration "$duration" --fault-at "$at" --robustness --correction-guard "$@"
  python3 "$ROOT/scripts/fault_metrics.py" "$OUT/$scenario" "$control" --correction-guard
done
