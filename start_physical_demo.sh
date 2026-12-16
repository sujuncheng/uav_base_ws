#!/bin/bash
# 实机启动。控制器与任务分别管理，任务退出、异常或 Ctrl+C 不关闭控制器。
set -u
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || exit 1
DEMO_LAUNCH=waypoint_cpp.launch
PROFILE=physical
ODOM_OVERRIDE=config
for arg in "$@"; do
    case "$arg" in
        --py) DEMO_LAUNCH=waypoint_py.launch ;;
        --cpp) DEMO_LAUNCH=waypoint_cpp.launch ;;
        --skip-odom-check) PROFILE=no_odom; ODOM_OVERRIDE=false ;;
        -h|--help)
            echo "bash start_physical_demo.sh [--cpp|--py] [--skip-odom-check]"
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
nodes="$(timeout 5 rosnode list)" || { echo "[ERROR] 无法连接实机 ROS Master"; exit 1; }
if grep -Eq '^/(uav_ctrl_node|waypoint_demo)$' <<<"$nodes" || pgrep -x uav_ctrl_node >/dev/null; then
    echo "[ERROR] 已有控制器或任务，拒绝重复启动。请确认现有任务及飞控状态。"
    exit 1
fi
if [[ "$ODOM_OVERRIDE" == false ]]; then
    echo "[WARN] 本次明确关闭外部里程计预检和看门狗"
fi
check_inputs 12 "$PROFILE" || exit 1
mkdir -p logs || exit 1
CTRL_LOG="$SCRIPT_DIR/logs/physical_ctrl_$(date +%Y%m%d_%H%M%S)_$.log"
# 独立会话，不让前台任务的信号或父 shell 退出中断飞行处置。
setsid roslaunch --wait uav_ctrl ctrl.launch if_physical:=true use_ext_odom:="$ODOM_OVERRIDE" \
    goal_heartbeat_timeout:=1.0 </dev/null >"$CTRL_LOG" 2>&1 &
CTRL_PID=$!
echo "[INFO] 独立控制器 roslaunch PID=$CTRL_PID，日志 $CTRL_LOG"
echo "[INFO] 任务退出不终止控制器。确认飞控上锁且无需继续处置后，用 rosnode kill /uav_ctrl_node 停止。"
for _ in $(seq 1 20); do
    if ! kill -0 "$CTRL_PID" 2>/dev/null; then
        tail -n 20 "$CTRL_LOG"; exit 1
    fi
    if timeout 2 rosnode ping -c 1 /uav_ctrl_node >/dev/null 2>&1; then
        run_waypoints "$DEMO_LAUNCH"
        exit $?
    fi
    sleep 0.2
done
echo "[ERROR] 控制器未就绪，请检查 $CTRL_LOG"
exit 1
