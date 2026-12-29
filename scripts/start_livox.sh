#!/bin/bash
# Communication owns its own ROS launch session. Localization is supervised separately.
set -u
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || exit 1
cd "$SCRIPT_DIR" || exit 1
case "$1" in
    lio|platform)
        ENTRY=start_px4_LIO.sh
        if [[ "$1" == platform ]]; then ENTRY=start_physical.sh; fi
        TARGET=(uav_bringup localization.launch) ;;
    calib) ENTRY=start_calibration.sh; TARGET=(lidar_imu_init livox_mid360.launch) ;;
    *) exit 2 ;;
esac
MODE="$1"
shift
RVIZ_ENABLE="false"
FCU_URL=""
MODEL=""
VEHICLE=""
MAPPING_CONFIG=""
CONTROL_CONFIG="$SCRIPT_DIR/src/uav_ctrl/config/uav_ctrl.yaml"
DRIVER_ARGS=()
COMM_ARGS=()
IGNORE_IMU_RATE="false"

usage() {
    echo "Usage: bash $ENTRY [--vehicle DIR] [--mid360|--mid360s|--mid360l] [--mapping-config YAML] [--fcu <url>] [--rviz] [--ignore-imu-rate]"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --rviz)
            RVIZ_ENABLE="true"
            ;;
        --mid360|--mid360s|--mid360l)
            [[ -z "$MODEL" ]] || { usage; exit 2; }
            MODEL="${1#--}" ;;
        --vehicle|--mapping-config)
            [[ -n "${2:-}" ]] || { usage; exit 2; }
            if [[ "$1" == --vehicle ]]; then VEHICLE="$2"; else MAPPING_CONFIG="$2"; fi
            shift ;;
        --fcu)
            if [ $# -lt 2 ] || [ -z "$2" ]; then
                echo "[ERROR] --fcu 需要指定飞控地址，例如: --fcu /dev/ttyACM0:921600"
                exit 1
            fi
            FCU_URL="$2"
            shift
            ;;
        --fcu=*)
            [[ "$1" != --fcu= ]] || { usage; exit 2; }
            FCU_URL="${1#*=}"
            ;;
        --ignore-imu-rate)
            IGNORE_IMU_RATE="true"
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] 未知参数: $1"
            usage
            exit 1
            ;;
    esac
    shift
done

if [ ! -f "${SCRIPT_DIR}/devel/setup.bash" ]; then
    echo "[ERROR] 未找到 devel/setup.bash，请先在工作空间根目录执行编译："
    echo "        catkin_make  或  bash src/livox_ros_driver2/build.sh"
    exit 1
fi

set +u
# shellcheck disable=SC1090
source "${SCRIPT_DIR}/devel/setup.bash" || exit 1
set -u

# Resolve a single airframe before opening any hardware. Arguments remain separate
# strings throughout, including when a local configuration path contains spaces.
if [[ -n "$VEHICLE" ]]; then
    [[ -z "$MAPPING_CONFIG" ]] || { usage; exit 2; }
    VEHICLE="$(cd "$VEHICLE" && pwd -P)" || exit 2
    args=("$MODE" "$VEHICLE" --with-system-id)
    if [[ -n "$MODEL" ]]; then args+=(--model "$MODEL"); fi
    settings="$(python3 scripts/vehicle.py "${args[@]}")" || exit 2
    mapfile -t fields <<<"$settings"
    MODEL="${fields[0]}"
    FCU_URL="${FCU_URL:-${fields[1]}}"
    DRIVER_ARGS+=("config_file:=$VEHICLE/lidar.json")
    COMM_ARGS+=("mavros_config:=$VEHICLE/mavros.yaml" "tgt_system:=${fields[2]}")
    if [[ "$MODE" == calib ]]; then
        TARGET+=("config_file:=$VEHICLE/calibration.yaml")
    else
        TARGET+=("config_file:=$VEHICLE/mapping.yaml")
    fi
    if [[ -f "$VEHICLE/control.yaml" ]]; then CONTROL_CONFIG="$VEHICLE/control.yaml"; fi
    export UAV_DATA_DIR="${UAV_DATA_DIR:-$VEHICLE/data}"
    echo "[INFO] 机体配置 $VEHICLE  型号 $MODEL  数据 $UAV_DATA_DIR"
elif [[ -n "$MAPPING_CONFIG" ]]; then
    [[ "$MODE" != calib && -f "$MAPPING_CONFIG" ]] || { usage; exit 2; }
    TARGET+=("config_file:=$(realpath "$MAPPING_CONFIG")")
elif [[ "${MODEL:-mid360s}" != mid360s && "$MODE" != calib ]]; then
    echo "[ERROR] 仓库预置外参属于 Mid360s。请用 --vehicle 或 --mapping-config 指定该机体的配置。" >&2
    exit 2
fi
case "${MODEL:-mid360s}" in
    mid360)  LIVOX_LAUNCH="msg_MID360.launch" ;;
    mid360s) LIVOX_LAUNCH="msg_MID360s.launch" ;;
    mid360l) LIVOX_LAUNCH="msg_MID360l.launch" ;;
    *) usage; exit 2 ;;
esac
FCU_URL="${FCU_URL:-/dev/ttyACM0:921600}"

# ---- 上电预检 1：防止重复启动 ----
mkdir -p logs || exit 1
exec 9>logs/launch.lock || exit 1
if ! flock -n 9; then
    echo "[ERROR] 同一工作空间已有建图或标定脚本在运行。"
    exit 1
fi
if [[ "${ROS_MASTER_URI:-}" =~ :11321(/|$) ]]; then
    echo "[ERROR] 当前终端指向仿真专用 Master，拒绝连接设备。" >&2
    exit 1
fi
if NODES="$(timeout 3 rosnode list 2>/dev/null)"; then
    if [[ "$(timeout 3 rosparam get /use_sim_time 2>/dev/null)" == true ]]; then
        echo "[ERROR] ROS Master 使用仿真时钟，拒绝连接设备。" >&2
        exit 1
    fi
    EXISTING_NODES="$(grep -E '^/(uav_ctrl_node|waypoint_demo|mavros|livox_lidar_publisher2|laserMapping|laserMapping_c|px4_realsense_bridge_node)$' <<<"$NODES" || true)"
    if [ -n "${EXISTING_NODES}" ]; then
        echo "[ERROR] 检测到以下相关 ROS 节点已在运行，请先关闭后再启动："
        echo "${EXISTING_NODES}"
        exit 1
    fi
fi
if pgrep -f '^([^ ]*/)?(livox_ros_driver2_node|fastlio_mapping(_c)?|px4_realsense_bridge_node|mavros_node)( |$)' >/dev/null 2>&1; then
    echo "[ERROR] 检测到残留的 Livox/FAST-LIO/Bridge 进程，请先清理后再启动。"
    exit 1
fi

# ---- 上电预检 2：飞控串口设备与权限检查 ----
if [[ "${FCU_URL}" == /dev/* ]]; then
    FCU_DEV="${FCU_URL%%:*}"
    if [ ! -e "${FCU_DEV}" ]; then
        echo "[ERROR] 未找到飞控串口设备: ${FCU_DEV}"
        echo "        请检查飞控 USB/串口接线，或通过 --fcu 指定正确设备（如 --fcu /dev/ttyTHS1:921600）。"
        exit 1
    fi
    if [ ! -r "${FCU_DEV}" ] || [ ! -w "${FCU_DEV}" ]; then
        echo "[ERROR] 当前用户无 ${FCU_DEV} 读写权限。"
        echo "        请执行: sudo usermod -aG dialout \$USER  并重新登录后重试。"
        exit 1
    fi
fi

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
MAVROS_LOG="${LOG_DIR}/${MODE}_mavros_${TIMESTAMP}.log"
LIVOX_LOG="${LOG_DIR}/${MODE}_livox_${TIMESTAMP}.log"

PIDS=()
PROTECT_COMM=false
CTRL_PID=""
STOPPING=false

# Never signal an unrelated controller by ROS name or a recycled process ID.
owns_controller() {
    [[ -n "$CTRL_PID" ]] && kill -0 "$CTRL_PID" 2>/dev/null &&
        grep -qx "$CTRL_PID" <<<"$(jobs -p)"
}

stop_platform_controller() {
    echo "[INFO] 正在确认飞控已上锁..."
    if ! timeout -k 1 6 python3 scripts/check_shutdown.py; then
        echo "[WARN] 保留控制器和通信。确认飞控连接正常且已上锁后，请再按 Ctrl+C。"
        return 1
    fi
    # roslaunch handles TERM by gracefully stopping its own ROS nodes. Keep
    # localization and MAVROS available until the launcher has finished.
    if owns_controller; then
        echo "[INFO] 已确认飞控上锁，正在停止本次启动的 /uav_ctrl_node..."
        kill -TERM "$CTRL_PID" 2>/dev/null || true
        local i
        for ((i=0; i<200; i++)); do
            kill -0 "$CTRL_PID" 2>/dev/null || break
            sleep 0.1
        done
        if owns_controller; then
            echo "[WARN] 控制器启动器尚未退出，保留定位和通信。请检查控制器日志。"
            return 1
        fi
        wait "$CTRL_PID" 2>/dev/null || true
    fi
    CTRL_PID=""
}

can_stop() {
    local nodes
    if [[ "$PROTECT_COMM" == true ]] && kill -0 "$MAVROS_PID" 2>/dev/null; then
        # Only an explicit Ctrl+C in the platform terminal owns this shutdown.
        if [[ "$MODE" == platform && "$1" == 130 && -n "$CTRL_PID" ]]; then
            stop_platform_controller || return 1
        fi
        # Keep the existing protection for external controllers, terminal
        # disconnects, and an unavailable Master.
        if owns_controller || pgrep -x uav_ctrl_node >/dev/null ||
           ! nodes="$(timeout -k 1 3 rosnode list 2>/dev/null)" ||
           grep -qx '/uav_ctrl_node' <<<"$nodes"; then
            echo "[WARN] 控制器仍在运行或无法核实状态，保留通信。请先确认飞控状态并结束控制器。"
            return 1
        fi
    fi
    return 0
}

stop_requested() {
    [[ "$STOPPING" == false ]] || return 0
    STOPPING=true
    if can_stop "$1"; then exit "$1"; fi
    STOPPING=false
}

stop_localization() {
    local pid
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    for pid in "${PIDS[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
    PIDS=()
}

cleanup() {
    trap - EXIT
    trap '' INT TERM HUP
    stop_localization
    if [[ -n "${MAVROS_PID:-}" ]]; then
        kill -TERM "$MAVROS_PID" 2>/dev/null || true
        wait "$MAVROS_PID" 2>/dev/null || true
    fi
    echo "[INFO] 已退出。日志保存在 $MAVROS_LOG 和 $LIVOX_LOG"
}
trap cleanup EXIT
trap 'stop_requested 130' INT
trap 'stop_requested 143' TERM
trap 'stop_requested 129' HUP

echo "[1/3] 启动独立 MAVROS 通信会话"
setsid roslaunch uav_bringup communication.launch fcu_url:="$FCU_URL" "${COMM_ARGS[@]}" </dev/null >"$MAVROS_LOG" 2>&1 &
MAVROS_PID=$!
echo "[INFO] MAVROS 启动器 PID=$MAVROS_PID，日志 $MAVROS_LOG"

echo "[INFO] 等待 MAVROS 并请求 200 Hz HIGHRES_IMU 数据..."
IMU_RATE_REQUESTED=false
for _ in $(seq 1 15); do
    if ! kill -0 "${MAVROS_PID}" 2>/dev/null; then
        echo "[ERROR] MAVROS 启动失败，最近日志如下："
        tail -n 20 "${MAVROS_LOG}"
        exit 1
    fi
    if timeout 2 rosservice list 2>/dev/null | grep -q "^/mavros/set_message_interval$"; then
        if timeout 3 rosservice call /mavros/set_message_interval 105 200 2>/dev/null | grep -q "success: True"; then
            echo "[INFO] 已请求 HIGHRES_IMU 200 Hz，实际接收频率以预检为准。"
            IMU_RATE_REQUESTED=true
            break
        fi
    fi
    sleep 1
done

if [ "${IMU_RATE_REQUESTED}" = false ]; then
    if [ "${IGNORE_IMU_RATE}" = true ]; then
        echo "[WARN] HIGHRES_IMU 频率请求失败（已指定 --ignore-imu-rate，继续启动）。"
    else
        echo "[ERROR] HIGHRES_IMU (105) 频率请求失败，中止启动！"
        echo "        请检查飞控供电、串口波特率与 MAVROS 连接日志: ${MAVROS_LOG}"
        echo "        （如确需跳过此检查用于离线调试，可附加 --ignore-imu-rate）"
        exit 1
    fi
fi

echo "[2/3] 后台启动 Livox 驱动 (${LIVOX_LAUNCH}，日志: ${LIVOX_LOG})..."
setsid roslaunch --wait livox_ros_driver2 "${LIVOX_LAUNCH}" "${DRIVER_ARGS[@]}" >"${LIVOX_LOG}" 2>&1 &
LIVOX_PID=$!
PIDS+=("$LIVOX_PID")
sleep 2

if ! kill -0 "${LIVOX_PID}" 2>/dev/null; then
    echo "[ERROR] Livox 驱动 (${LIVOX_LAUNCH}) 启动失败，最近日志如下："
    tail -n 20 "${LIVOX_LOG}"
    exit 1
fi
if ! kill -0 "${MAVROS_PID}" 2>/dev/null; then
    echo "[ERROR] MAVROS 在启动阶段异常退出，最近日志如下："
    tail -n 20 "${MAVROS_LOG}"
    exit 1
fi

# The command acknowledgement alone does not establish the received rate.
PREFLIGHT=()
if [ "$IGNORE_IMU_RATE" = true ]; then
    PREFLIGHT+=(--ignore-imu-rate)
fi
if ! timeout -k 2 15 python3 scripts/check_sensors.py "${PREFLIGHT[@]}"; then
    echo "[ERROR] 传感器数据预检失败，停止启动。"
    exit 1
fi
for pid in "$MAVROS_PID" "${PIDS[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
        echo "[ERROR] 预检期间后台进程退出。"
        exit 1
    fi
done

echo "[3/3] 启动 ${TARGET[*]}，按 Ctrl+C 结束。"
if [ "$MODE" = calib ]; then
    RESULT_DIR="src/LiDAR_IMU_Init/result"
    if [[ -n "${UAV_DATA_DIR:-}" ]]; then RESULT_DIR="$UAV_DATA_DIR/lidar_imu_init/result"; fi
    echo "[INFO] 请等待精标定完成，结果保存在 $RESULT_DIR/Initialization_result.txt"
fi
setsid roslaunch --wait "${TARGET[@]}" rviz:="$RVIZ_ENABLE" &
PIDS+=("$!")
if [[ "$MODE" != calib ]]; then PROTECT_COMM=true; fi
if [[ "$MODE" == platform ]]; then
    # shellcheck source=scripts/demo_common.sh
    source scripts/demo_common.sh || exit 1
    if start_controller physical config platform; then
        echo "[INFO] 基础平台已启动，未发送航点。任务由独立终端启动。"
    else
        echo "[ERROR] 控制器未确认启动。保留基础服务供排查，未启动任何任务。"
    fi
fi

# An interrupted wait does not imply that a child exited.
while :; do
    kill -0 "$MAVROS_PID" 2>/dev/null || { echo "[ERROR] MAVROS 已退出"; exit 1; }
    for pid in "${PIDS[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            if [[ "$MODE" == calib ]]; then exit 1; fi
            echo "[ERROR] 驱动、桥接或建图已退出。保留 MAVROS 与 ROS Master。"
            if [[ "$MODE" == platform ]]; then
                echo "[INFO] 飞控上锁后按 Ctrl+C，关闭本次启动的控制器和通信。"
            else
                echo "[INFO] 确认独立控制器已停止后按 Ctrl+C 退出。"
            fi
            stop_localization
            while kill -0 "$MAVROS_PID" 2>/dev/null; do wait "$MAVROS_PID"; done
            exit 1
        fi
    done
    wait -n
done
