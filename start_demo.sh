#!/bin/bash
# Select the target before resolving the mission or touching its parameters.
set -e
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
usage() {
    echo "Usage: bash start_demo.sh (--sim|--physical) [--cpp|--py] [config.yaml]"
}
case "${1:-}" in
    --sim)
        unset ROS_HOSTNAME
        export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11321 ;;
    --physical) ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac
target="$1"
shift
demo=waypoint_cpp.launch
case "${1:-}" in
    --cpp) shift ;;
    --py) demo=waypoint_py.launch; shift ;;
esac
if (( $# > 1 )) || [[ "${1:-}" == -* ]]; then usage >&2; exit 2; fi
# shellcheck disable=SC1091
source devel/setup.bash --extend
source scripts/demo_common.sh
timeout -k 1 4 python3 scripts/check_target.py "$target"
timeout -k 1 3 rosnode ping -c 1 /uav_ctrl_node >/dev/null
run_waypoints "$demo" "${1:-}"
