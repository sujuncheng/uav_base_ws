#!/bin/bash
# 实机启动。控制器与任务分别管理，任务退出、异常或 Ctrl+C 不关闭控制器。
set -u
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || exit 1
DEMO_LAUNCH=waypoint_cpp.launch
PROFILE=physical
CONTROL_CONFIG="$SCRIPT_DIR/src/uav_ctrl/config/uav_ctrl.yaml"
ODOM_OVERRIDE=config
for arg in "$@"; do
    case "$arg" in
        --control-config=*) CONTROL_CONFIG="${arg#*=}"
            [[ -f "$CONTROL_CONFIG" ]] || { echo "[ERROR] 控制器配置不存在"; exit 2; }
            CONTROL_CONFIG="$(realpath "$CONTROL_CONFIG")" || exit 2 ;;
        --py) DEMO_LAUNCH=waypoint_py.launch ;;
        --cpp) DEMO_LAUNCH=waypoint_cpp.launch ;;
        --skip-odom-check) PROFILE=no_odom; ODOM_OVERRIDE=false ;;
        -h|--help)
            echo "bash start_physical_demo.sh [--cpp|--py] [--skip-odom-check] [--control-config=/path/to/control.yaml]"
            echo "--skip-odom-check 同时关闭外部里程计预检和运行时监测，仅适用于不用外部里程计的配置。"
            exit 0 ;;
        *) echo "[ERROR] 未知参数 $arg"; exit 1 ;;
    esac
done
[[ -f devel/setup.bash ]] || { echo "[ERROR] 请先 catkin_make"; exit 1; }
set +u
# shellcheck disable=SC1091
source devel/setup.bash --extend || exit 1
set -u
# shellcheck source=scripts/demo_common.sh
source scripts/demo_common.sh || exit 1
start_controller "$PROFILE" "$ODOM_OVERRIDE" || exit 1
run_waypoints "$DEMO_LAUNCH"
