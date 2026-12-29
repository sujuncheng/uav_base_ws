#!/bin/bash
# Use one profile per checkout. "full" explicitly clears a cached Catkin whitelist.
set -eo pipefail
cd "$(dirname "$0")"
profile="${1:-full}"
core="uav_ctrl;uav_client;uav_demo"
case "$profile" in
    full) packages="" ;;
    localization) packages="uav_lio_common;livox_ros_driver2;fast_lio;lidar_imu_init;px4_realsense_bridge;uav_bringup" ;;
    sim) packages="$core;uav_sim;uav_cam;uav_servo;uav_bringup" ;;
    core) packages="$core" ;;
    *) echo "Usage: bash build.sh [localization|full|sim|core]"; exit 2 ;;
esac
source /opt/ros/noetic/setup.bash
args=()
# Changing an environment variable alone does not invalidate Catkin's CMake cache.
if [[ -n "${LIVOX_SDK2_ROOT:-}" ]]; then args+=(--force-cmake); fi
catkin_make -j"${JOBS:-4}" "${args[@]}" -DCATKIN_WHITELIST_PACKAGES="$packages"
