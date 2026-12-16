#!/bin/bash
# Use one profile per checkout. "full" explicitly clears a cached Catkin whitelist.
set -eo pipefail
cd "$(dirname "$0")"
profile="${1:-full}"
core="uav_ctrl;uav_client;uav_demo"
case "$profile" in
    full) packages="" ;;
    sim) packages="$core;uav_sim;uav_cam;uav_servo" ;;
    core) packages="$core" ;;
    *) echo "Usage: bash build.sh [full|sim|core]"; exit 2 ;;
esac
source /opt/ros/noetic/setup.bash
catkin_make -j"${JOBS:-4}" -DCATKIN_WHITELIST_PACKAGES="$packages"
