#!/usr/bin/env bash
# Phase 0 sanity check — run while the simulation is up:
#
#   ros2 launch unitree_go2_sim unitree_go2_launch.py rviz:=true      # terminal 1
#   ./tools/phase0_sanity_check.sh                                    # terminal 2
#
# Writes a report to /tmp/go2_phase0_report.txt and exits non-zero if any
# expected topic is silent.
set -uo pipefail

REPORT=${REPORT:-/tmp/go2_phase0_report.txt}
HZ_WINDOW=${HZ_WINDOW:-6}
FAILED=()

TOPICS=(
  /clock
  /imu/data
  /gps/fix
  /odom
  /joint_states
  /velodyne_points/points
  /unitree_lidar/points
  /d455/depth_image
  /d455/points
  /d455/camera_info
  /rgb_image
)

{
  echo "Go2 sim — Phase 0 sanity check"
  echo "date: $(date -Is)"
  echo "ROS_DISTRO=${ROS_DISTRO:-unset}  RMW=${RMW_IMPLEMENTATION:-default}"
  echo
  echo "== topic rates (${HZ_WINDOW}s window) =="
} > "$REPORT"

for t in "${TOPICS[@]}"; do
  out=$(timeout "$HZ_WINDOW" ros2 topic hz "$t" 2>/dev/null | grep -m1 "average rate")
  if [[ -z "$out" ]]; then
    printf '%-28s SILENT\n' "$t" | tee -a "$REPORT"
    FAILED+=("$t")
  else
    printf '%-28s %s\n' "$t" "$out" | tee -a "$REPORT"
  fi
done

{
  echo
  echo "== GPS fix (check lat/lon are not NaN, note covariance) =="
  timeout 10 ros2 topic echo /gps/fix --once 2>/dev/null
  echo
  echo "== GPS fix after covariance relay (only if go2_localization is running) =="
  timeout 5 ros2 topic echo /gps/fix_cov --once 2>/dev/null || echo "(relay not running)"
  echo
  echo "== D455 camera_info (fx, fy, cx, cy, frame_id) =="
  timeout 10 ros2 topic echo /d455/camera_info --once 2>/dev/null
  echo
  echo "== depth image encoding =="
  timeout 10 ros2 topic echo /d455/depth_image --field encoding --once 2>/dev/null
  echo
  echo "== point cloud fields (FAST-LIO needs a per-point 'time' field) =="
  timeout 10 ros2 topic echo /velodyne_points/points --field fields --once 2>/dev/null
  echo
  echo "== TF frames =="
  timeout 15 ros2 run tf2_ros tf2_echo map base_footprint 2>&1 | head -12
  echo
  echo "== resource budget while the sim runs =="
  echo "-- CPU/RAM (top 8 by CPU)"
  ps -eo pcpu,pmem,comm --sort=-pcpu | head -9
  echo "-- memory"
  free -h
  echo "-- GPU"
  nvidia-smi --query-gpu=name,utilization.gpu,memory.used,memory.total \
    --format=csv 2>/dev/null || echo "(no nvidia-smi)"
  echo "-- Gazebo real time factor"
  timeout 8 gz topic -e -t /stats -n 3 2>/dev/null | grep -A2 real_time_factor | head -6 \
    || echo "(gz stats unavailable)"
} >> "$REPORT" 2>&1

echo
echo "full report: $REPORT"
if (( ${#FAILED[@]} )); then
  echo "FAIL — silent topics: ${FAILED[*]}"
  exit 1
fi
echo "PASS — every expected topic is publishing"
