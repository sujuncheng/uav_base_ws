#!/bin/bash
# 一键启动 PX4 SITL 仿真 + uav_ctrl 安全底座 + uav_demo 极简定点任务（支持无图形化 SSH 终端）
# 用法:
#   bash start_sim_demo.sh                 # 默认 C++ 任务模板；有桌面开 Gazebo，无桌面自动无头
#   bash start_sim_demo.sh --py            # 使用 Python 版任务模板
#   bash start_sim_demo.sh --headless      # 强制无头 Gazebo 模式

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}" || exit 1

DEMO_LAUNCH="waypoint_cpp.launch"
GUI_ARG="true"
if [ -z "${DISPLAY:-}" ]; then
    GUI_ARG="false"
fi

usage() {
    echo "Usage: bash start_sim_demo.sh [--cpp|--py] [--headless|--gui]"
}

for arg in "$@"; do
    case "$arg" in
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

# shellcheck disable=SC1091
set +u
source "${SCRIPT_DIR}/devel/setup.bash"
set -u

# ---- 预检：防止重复启动残留仿真或控制节点 ----
if pgrep -x "uav_ctrl_node|gzserver" >/dev/null 2>&1; then
    echo "[ERROR] 检测到残留的 uav_ctrl_node 或 gzserver 进程，请先清理后再启动仿真。"
    exit 1
fi

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
SIM_LOG="${LOG_DIR}/sim_${TIMESTAMP}.log"
CTRL_LOG="${LOG_DIR}/sim_ctrl_${TIMESTAMP}.log"

SIM_PID=""
CTRL_PID=""
SIM_USE_PGROUP=false
CTRL_USE_PGROUP=false
CLEANED_UP=false

stop_proc() {
    local pid="$1"
    local name="$2"
    local use_pgroup="$3"
    if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
        echo "[INFO] 正在关闭 ${name} (PID: ${pid})..."
        if [ "${use_pgroup}" = true ]; then
            kill -TERM -- "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
        else
            kill -TERM "${pid}" 2>/dev/null || true
        fi
        for _ in $(seq 1 50); do
            if ! kill -0 "${pid}" 2>/dev/null; then
                return 0
            fi
            sleep 0.1
        done
        echo "[WARN] ${name} 未在 5s 内退出，强制清理进程组..."
        if [ "${use_pgroup}" = true ]; then
            kill -KILL -- "-${pid}" 2>/dev/null || kill -KILL "${pid}" 2>/dev/null || true
        else
            kill -KILL "${pid}" 2>/dev/null || true
        fi
    fi
}

cleanup() {
    if [ "${CLEANED_UP}" = true ]; then
        return
    fi
    CLEANED_UP=true
    echo ""
    stop_proc "${CTRL_PID}" "uav_ctrl" "${CTRL_USE_PGROUP}"
    stop_proc "${SIM_PID}" "uav_sim" "${SIM_USE_PGROUP}"
    echo "[INFO] 已退出。后台日志保存在:"
    echo "       SIM : ${SIM_LOG}"
    echo "       CTRL: ${CTRL_LOG}"
}

trap cleanup INT TERM EXIT

echo "[1/3] 后台启动 PX4 SITL + Gazebo + MAVROS (gui:=${GUI_ARG}, 日志: ${SIM_LOG})..."
if command -v setsid >/dev/null 2>&1; then
    setsid roslaunch uav_sim sim.launch gui:="${GUI_ARG}" >"${SIM_LOG}" 2>&1 &
    SIM_PID=$!
    SIM_USE_PGROUP=true
else
    roslaunch uav_sim sim.launch gui:="${GUI_ARG}" >"${SIM_LOG}" 2>&1 &
    SIM_PID=$!
fi

echo "[INFO] 等待 /mavros/local_position/pose 就绪..."
READY=false
for _ in $(seq 1 45); do
    if ! kill -0 "${SIM_PID}" 2>/dev/null; then
        echo "[ERROR] 仿真启动失败，最近日志如下："
        tail -n 25 "${SIM_LOG}"
        exit 1
    fi
    if timeout 2 rostopic list 2>/dev/null | grep -q "^/mavros/local_position/pose$"; then
        READY=true
        break
    fi
    sleep 1
done

if [ "${READY}" = false ]; then
    echo "[ERROR] 等待 MAVROS 超时，请检查日志: ${SIM_LOG}"
    exit 1
fi

echo "[2/3] 后台启动 uav_ctrl 飞控安全执行底座 (日志: ${CTRL_LOG})..."
if command -v setsid >/dev/null 2>&1; then
    setsid roslaunch --wait uav_ctrl ctrl.launch if_physical:=false >"${CTRL_LOG}" 2>&1 &
    CTRL_PID=$!
    CTRL_USE_PGROUP=true
else
    roslaunch --wait uav_ctrl ctrl.launch if_physical:=false >"${CTRL_LOG}" 2>&1 &
    CTRL_PID=$!
fi
sleep 2

if ! kill -0 "${CTRL_PID}" 2>/dev/null; then
    echo "[ERROR] uav_ctrl 启动失败，最近日志如下："
    tail -n 20 "${CTRL_LOG}"
    exit 1
fi

echo "[3/3] 前台启动极简定点任务模板 (${DEMO_LAUNCH})..."
echo "[INFO] 按 Ctrl+C 将自动停止任务、底座与仿真环境（含 Gazebo/PX4 进程组）。"
roslaunch --wait uav_demo "${DEMO_LAUNCH}"
