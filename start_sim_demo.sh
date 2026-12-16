#!/bin/bash
# 一键启动 PX4 SITL 仿真 + uav_ctrl 安全底座 + uav_demo 极简定点任务（支持无图形化 SSH 终端）
# 用法:
#   bash start_sim_demo.sh                 # 默认 C++ 任务模板；有桌面开 Gazebo，无桌面自动无头
#   bash start_sim_demo.sh --py            # 使用 Python 版任务模板
#   bash start_sim_demo.sh --headless      # 强制无头 Gazebo 模式

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}" || exit 1

CONTROL_CONFIG="$SCRIPT_DIR/src/uav_ctrl/config/uav_ctrl.yaml"
PLATFORM_ONLY=false
AUTO_START=true
DEMO_LAUNCH="waypoint_cpp.launch"
GUI_ARG="true"
if [ -z "${DISPLAY:-}" ]; then
    GUI_ARG="false"
fi

usage() {
    echo "Usage: bash start_sim_demo.sh [--cpp|--py] [--headless|--gui] [--platform-only [--auto-start]]"
}

for arg in "$@"; do
    case "$arg" in
        --platform-only) PLATFORM_ONLY=true; AUTO_START=false ;;
        --auto-start) AUTO_START=true ;;
        --py)       DEMO_LAUNCH="waypoint_py.launch" ;;
        --cpp)      DEMO_LAUNCH="waypoint_cpp.launch" ;;
        --headless) GUI_ARG="false" ;;
        --gui)      GUI_ARG="true" ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] 未知参数: $arg"
            usage
            exit 1
            ;;
    esac
done

if [ ! -f "${SCRIPT_DIR}/devel/setup.bash" ]; then
    echo "[ERROR] 未找到 devel/setup.bash，请先在工作空间根目录执行 catkin_make。"
    exit 1
fi

# shellcheck source=scripts/demo_common.sh
source scripts/demo_common.sh || exit 1
ORIG_ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH:-}"
set +u
# shellcheck disable=SC1090
source "${SCRIPT_DIR}/devel/setup.bash" --extend || exit 1

# Catkin setup.bash 会重建 ROS_PACKAGE_PATH 并丢弃 .bashrc 中手动追加的非 Catkin 路径
# （例如 PX4-Autopilot 与 sitl_gazebo），此处将原有额外路径去重补回末尾
if [ -n "${ORIG_ROS_PACKAGE_PATH}" ]; then
    IFS=':' read -ra _ORIG_RPP_LIST <<< "${ORIG_ROS_PACKAGE_PATH}"
    for _rpp_item in "${_ORIG_RPP_LIST[@]}"; do
        if [ -n "${_rpp_item}" ] && [[ ":${ROS_PACKAGE_PATH}:" != *":${_rpp_item}:"* ]]; then
            export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${_rpp_item}"
        fi
    done
fi

# 若在无 .bashrc 的 SSH 会话中运行且仍未找到 mavlink_sitl_gazebo，尝试自动加载本地 PX4 SITL 环境
if ! rospack find mavlink_sitl_gazebo >/dev/null 2>&1; then
    PX4_DIR="${PX4_ROOT:-${HOME}/PX4-Autopilot}"
    if [ -f "${PX4_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash" ]; then
        # shellcheck disable=SC1090
        source "${PX4_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash" "${PX4_DIR}" "${PX4_DIR}/build/px4_sitl_default" >/dev/null 2>&1
        export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${PX4_DIR}:${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
    elif [ -f "${PX4_DIR}/Tools/setup_gazebo.bash" ]; then
        # shellcheck disable=SC1090
        source "${PX4_DIR}/Tools/setup_gazebo.bash" "${PX4_DIR}" "${PX4_DIR}/build/px4_sitl_default" >/dev/null 2>&1
        export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${PX4_DIR}:${PX4_DIR}/Tools/sitl_gazebo"
    fi
fi
set -u

if ! rospack find mavlink_sitl_gazebo >/dev/null 2>&1; then
    echo "[ERROR] 未在 ROS_PACKAGE_PATH 中找到 mavlink_sitl_gazebo（PX4 SITL Gazebo 包）。"
    echo "        请确认已编译 PX4-Autopilot 并正确导出 PX4_ROOT / setup_gazebo.bash / ROS_PACKAGE_PATH。"
    exit 1
fi

# ---- 预检：防止重复启动残留仿真或控制节点 ----

if pgrep -x px4 >/dev/null 2>&1 || pgrep -x uav_ctrl_node >/dev/null 2>&1 || \
   pgrep -x gzserver >/dev/null 2>&1 || \
   pgrep -x gzclient >/dev/null 2>&1; then
    echo "[ERROR] 检测到残留的 uav_ctrl_node 或 Gazebo 进程，请先清理后再启动仿真。"
    exit 1
fi

# 永远不复用已有 Master，防止把仿真命令发到实机 ROS 图。
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11321
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11355
if ! command -v ss >/dev/null || ss -ltn | grep -Eq ':(11321|11355) '; then
    echo "[ERROR] 请检查 ss 以及仿真专用端口 11321、11355 是否空闲。"
    exit 1
fi
LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}" || exit 1
exec 9>logs/launch.lock || exit 1
flock -n 9 || { echo "[ERROR] 已有实机或仿真会话"; exit 1; }
exec 8>logs/controller.lock || exit 1
flock -n 8 || { echo "[ERROR] 已有控制器或仿真会话"; exit 1; }
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
SIM_LOG="${LOG_DIR}/sim_${TIMESTAMP}.log"
CTRL_LOG="${LOG_DIR}/sim_ctrl_${TIMESTAMP}.log"

SIM_PID=""
CTRL_PID=""
MASTER_PID=""
ROSOUT_PID=""
# 子节点由 roslaunch 分别建立进程组。用本次启动标记识别启动器异常退出后留下的节点。
SIM_RUN_ID="$(cat /proc/sys/kernel/random/uuid)" || exit 1
LAUNCH_TIMEOUTS=("--sigint-timeout=4" "--sigterm-timeout=2")

stop_proc() {
    local pid="$1" name="$2" wait_secs="$3" signal="${4:-INT}" i
    [[ -n "$pid" ]] || return 0
    if kill -0 "$pid" 2>/dev/null; then
        echo "[INFO] 正在关闭 $name (PID: $pid)..."
        kill -s "$signal" "$pid" 2>/dev/null || true
        for ((i=0; i<wait_secs*10; i++)); do
            kill -0 "$pid" 2>/dev/null || break
            sleep 0.1
        done
        if kill -0 "$pid" 2>/dev/null; then
            echo "[WARN] $name 未在 ${wait_secs}s 内退出，尝试强制关闭。" >&2
            if [[ "$signal" != TERM ]]; then
                kill -TERM "$pid" 2>/dev/null || true
                sleep 1
            fi
            kill -KILL "$pid" 2>/dev/null || true
        fi
    fi
    wait "$pid" 2>/dev/null || true
}

remaining_nodes() {
    local pid
    while read -r pid; do
        if grep -zFxq "UAV_SIM_RUN_ID=$SIM_RUN_ID" "/proc/$pid/environ" 2>/dev/null; then
            echo "$pid"
        fi
    done < <(pgrep -x 'gzclient|gzserver|px4|mavros_node|uav_ctrl_node')
}

stop_remaining_nodes() {
    local signal pids
    for signal in TERM KILL; do
        mapfile -t pids < <(remaining_nodes)
        (( ${#pids[@]} )) || return 0
        echo "[WARN] 本次仿真仍有残留节点，发送 SIG$signal (PID: ${pids[*]})" >&2
        kill -s "$signal" "${pids[@]}" 2>/dev/null || true
        sleep 0.5
    done
    mapfile -t pids < <(remaining_nodes)
    (( ${#pids[@]} == 0 )) || { echo "[ERROR] 仿真节点未退出 (PID: ${pids[*]})" >&2; return 1; }
}

cleanup() {
    local rc=$?
    trap - EXIT
    trap '' INT TERM HUP
    echo ""
    # 先让 gzclient 的 ROS 插件退出，再由 roslaunch 停止 Gazebo 进程组。
    # 窗口可能已被手动关闭。即使插件失去响应，也要继续清理。
    if [[ "$GUI_ARG" == true && -n "$SIM_PID" ]] && kill -0 "$MASTER_PID" 2>/dev/null; then
        echo "[INFO] 正在关闭 Gazebo GUI..."
        timeout -k 1 2 rosnode kill /gazebo_gui >/dev/null 2>&1 || true
    fi
    # 外层等待时间覆盖 roslaunch 的 SIGINT (4s)、SIGTERM (2s) 和收尾时间。
    stop_proc "$CTRL_PID" "uav_ctrl" 9
    stop_proc "$SIM_PID" "uav_sim" 12
    stop_remaining_nodes || rc=1
    stop_proc "$ROSOUT_PID" "rosout" 3
    stop_proc "$MASTER_PID" "rosmaster" 2 TERM
    echo "[INFO] 日志 $SIM_LOG  $CTRL_LOG"
    exit "$rc"
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

# WSL2 上先启动本次独占的 Master，避免探测未监听的 IPv4 端口挂起。
# 后台进程单独建立会话，终端 Ctrl+C 由脚本统一按顺序处理。
MASTER_LOG="$LOG_DIR/rosmaster_$TIMESTAMP.log"
setsid rosmaster --core -p 11321 >"$MASTER_LOG" 2>&1 &
MASTER_PID=$!
for _ in $(seq 1 40); do
    if ss -ltn | grep -q ':11321 '; then break; fi
    sleep 0.25
done
if ! kill -0 "$MASTER_PID" 2>/dev/null || ! timeout 4 rosparam list >/dev/null; then
    echo "[ERROR] 仿真 Master 不可用 $MASTER_LOG"
    exit 1
fi
setsid rosrun rosout rosout __name:=rosout >"$LOG_DIR/rosout_$TIMESTAMP.log" 2>&1 &
ROSOUT_PID=$!
echo "[1/3] 独立仿真 $ROS_MASTER_URI  日志 $SIM_LOG"
UAV_SIM_RUN_ID="$SIM_RUN_ID" setsid roslaunch "${LAUNCH_TIMEOUTS[@]}" \
    uav_sim sim.launch gui:="$GUI_ARG" interactive:=false >"$SIM_LOG" 2>&1 &
SIM_PID=$!
for _ in $(seq 1 40); do
    kill -0 "$SIM_PID" 2>/dev/null || { tail -n 25 "$SIM_LOG"; exit 1; }
    if [[ "$(timeout 2 rosparam get /use_sim_time 2>/dev/null)" == "true" ]]; then break; fi
    sleep 0.25
done
if ! check_inputs 52 sim || ! kill -0 "$SIM_PID" 2>/dev/null; then
    tail -n 25 "$SIM_LOG"
    exit 1
fi
echo "[2/3] 启动仿真控制器 $CTRL_LOG"
UAV_SIM_RUN_ID="$SIM_RUN_ID" setsid roslaunch "${LAUNCH_TIMEOUTS[@]}" --wait \
    uav_ctrl ctrl.launch if_physical:=false sim_auto_start:="$AUTO_START" \
    goal_heartbeat_timeout:=1.0 >"$CTRL_LOG" 2>&1 &
CTRL_PID=$!
sleep 1
if ! kill -0 "$CTRL_PID" 2>/dev/null; then
    tail -n 20 "$CTRL_LOG"
    exit 1
fi
if [[ "$PLATFORM_ONLY" == true ]]; then
    echo "[3/3] 仿真平台已启动，sim_auto_start=$AUTO_START，使用 $ROS_MASTER_URI 接入上层任务；Ctrl+C 退出。"
    wait -n
    exit 1
fi
echo "[3/3] 启动航点任务 $DEMO_LAUNCH"
run_waypoints "$DEMO_LAUNCH"
exit $?
