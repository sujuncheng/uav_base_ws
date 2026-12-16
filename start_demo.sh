#!/bin/bash
# An existing physical platform owns MAVROS, localization and the controller.
set -e
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
case "${1:---cpp}" in
    --cpp) demo=waypoint_cpp.launch ;;
    --py) demo=waypoint_py.launch ;;
    *) echo "Usage: bash start_demo.sh [--cpp|--py] [config.yaml]"; exit 2 ;;
esac
if (( $# > 2 )); then exit 2; fi
source devel/setup.bash --extend
source scripts/demo_common.sh
timeout 3 rosnode ping -c 1 /uav_ctrl_node >/dev/null
run_waypoints "$demo" "${2:-}"
